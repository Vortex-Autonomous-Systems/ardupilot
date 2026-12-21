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
using Latch = AP_ExternalControl::LatchReason;
using Command = AP_ExternalControl::Command;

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
    uint16_t arm_calls = 0;
    uint16_t disarm_calls = 0;
    bool arm_works = true;
    ModeReason last_action_reason = ModeReason::UNKNOWN;
    // a disarm after a landing: it leaves the authority alone
    AP_Arming::Method last_disarm = AP_Arming::Method::LANDED;

    // Vortex F-19: the vehicle interface of the front door
    bool limits_set = false;        // false: the vehicle gives no limits
    bool floor_applies = true;
    bool is_landed = true;
    bool rc_valid = true;
    bool fence_ok = true;
    bool setpoint_works = true;
    bool mode_change_works = true;
    bool takeoff_works = true;
    bool segment_active = false;
    uint32_t segment_id = 1;            // changes at each start of a segment item
    bool script_item = false;           // a NAV_SCRIPT_TIME item of the mission in AUTO
    bool abandon_inside_arm = false;    // model a thread that gives up while the main thread arms
    uint32_t arm_delay_ms = 0;          // model an arm that waits for the logger
    uint32_t beat_session_inside_arm = 0;   // model a heartbeat from a different thread at the end of the arm
    uint16_t request_texts = 0;         // the texts "Companion requests control" (S-112)
    uint32_t crash_count = 0;
    float yaw_rad = 0.0f;
    uint16_t velocity_calls = 0;
    uint16_t trajectory_calls = 0;
    uint16_t attitude_calls = 0;
    uint16_t position_calls = 0;
    uint16_t airspeed_calls = 0;
    uint16_t takeoff_calls = 0;
    uint16_t set_mode_calls = 0;
    uint16_t end_segment_calls = 0;
    Vector3f last_velocity;
    TrajectorySetpoint last_trajectory {};
    AttitudeSetpoint last_attitude {};
    AP_Arming::Method last_arm_method = AP_Arming::Method::UNKNOWN;
    bool last_arm_checks = false;

    bool hold() override
    {
        hold_calls++;
        return hold_works;
    }
    bool arm(AP_Arming::Method method, bool do_arming_checks) override
    {
        arm_calls++;
        last_arm_method = method;
        last_arm_checks = do_arming_checks;
        time_us += uint64_t(arm_delay_ms) * 1000ULL;
        if (beat_session_inside_arm != 0) {
            heartbeat(beat_session_inside_arm, 1000000U);
        }
        if (abandon_inside_arm) {
            abandon_inside_arm = false;
            abandon_arm_request();
            EXPECT_TRUE(queue_arm_request(false));
        }
        return arm_works;
    }
    bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads) override
    {
        velocity_calls++;
        last_velocity = linear_velocity_ned_ms;
        return setpoint_works;
    }
    bool set_trajectory(const TrajectorySetpoint &sp) override
    {
        trajectory_calls++;
        last_trajectory = sp;
        return setpoint_works;
    }
    bool set_attitude(const AttitudeSetpoint &sp) override
    {
        attitude_calls++;
        last_attitude = sp;
        return setpoint_works;
    }
    bool set_global_position(const Location &loc) override
    {
        position_calls++;
        return setpoint_works;
    }
    bool set_airspeed(const float airspeed) override
    {
        airspeed_calls++;
        return setpoint_works;
    }
    bool end_segment() override
    {
        end_segment_calls++;
        return segment_active;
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
    // GUIDED, and a companion segment of a mission in AUTO
    bool in_external_control_mode() const override
    {
        return mode == MODE_GUIDED || in_companion_segment();
    }

    // as a real vehicle does, tell the authority about each request for a mode
    void set_mode(uint8_t new_mode, ModeReason reason)
    {
        note_mode_request(new_mode, reason);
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

    Latch latch() const
    {
        return status().latch_reason;
    }

protected:
    bool get_limits(Limits &limits) const override
    {
        limits.altitude_floor = floor_applies;
        if (!limits_set) {
            return true;
        }
        // the numbers of a Copter with default parameters
        limits.speed_ne_ms = 10.0f;
        limits.speed_up_ms = 2.5f;
        limits.speed_down_ms = 1.5f;
        limits.accel_ne_mss = 2.5f;
        limits.accel_d_mss = 1.0f;
        limits.lean_max_rad = radians(30.0f);
        limits.rate_max_rads = Vector3f(radians(180.0f), radians(180.0f), radians(90.0f));
        limits.thrust_min = 0.2f;
        limits.thrust_max = 0.8f;
        return true;
    }
    bool companion_mode(uint8_t &_mode) const override
    {
        _mode = MODE_GUIDED;
        return true;
    }
    bool landed() const override
    {
        return is_landed;
    }
    bool crash_event_count(uint32_t &count) const override
    {
        count = crash_count;
        return true;
    }
    bool rc_input_valid() const override
    {
        return rc_valid;
    }
    bool set_vehicle_mode(uint8_t new_mode) override
    {
        set_mode_calls++;
        if (mode_change_works) {
            set_mode(new_mode, ModeReason::DDS_COMMAND);
        }
        return mode_change_works;
    }
    bool start_takeoff(float alt_m) override
    {
        takeoff_calls++;
        return takeoff_works;
    }
    bool get_yaw_rad(float &_yaw_rad) const override
    {
        _yaw_rad = yaw_rad;
        return true;
    }
    bool get_current_location(Location &loc) const override
    {
        loc = Location();
        return true;
    }
    // home and the EKF origin are at the same place and height
    bool local_position_to_location(const Vector3p &position_ned_m, Location &loc) const override
    {
        loc = Location(0, 0, int32_t(-position_ned_m.z * 100), Location::AltFrame::ABOVE_HOME);
        return true;
    }
    bool height_above_home_m(const Location &loc, float &height_m) const override
    {
        height_m = loc.alt * 0.01f;
        return true;
    }
    bool inside_fence(const Location &loc) const override
    {
        return fence_ok;
    }
    void send_control_request_text() override
    {
        request_texts++;
    }
    bool in_companion_segment() const override
    {
        return mode == MODE_AUTO && segment_active;
    }
    uint32_t companion_segment_id() const override
    {
        return segment_id;
    }
    // as each vehicle: in a script item in_external_control_mode() is false
    bool in_script_control() const override
    {
        return mode == MODE_AUTO && script_item;
    }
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
        .companion_enabled = true,
        .companion_running = true,
        .no_rc_by_design = false,
        .alt_min_m = 2.0f,
    };

    // the session number of the last grant, and the heartbeat counter
    uint32_t session = 0;
    uint32_t heartbeat_counter = 0;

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
            beat();
            vehicle.update();
            ms -= step;
        }
    }

    // one heartbeat of a companion that has the session number of its grant
    void beat()
    {
        vehicle.heartbeat(session, ++heartbeat_counter);
    }

    void grant()
    {
        Reason deny;
        ASSERT_TRUE(vehicle.request_authority(deny, session));
        ASSERT_EQ(deny, Reason::NONE);
        ASSERT_NE(session, 0U);
    }

    // a request that must be refused because a latch is set
    void expect_latched()
    {
        Reason deny = Reason::NONE;
        uint32_t refused_session = 1;
        EXPECT_FALSE(vehicle.request_authority(deny, refused_session));
        EXPECT_EQ(deny, Reason::LATCHED);
        EXPECT_EQ(refused_session, 0U);
        EXPECT_EQ(vehicle.check_authority(), Result::NO_AUTHORITY);
        EXPECT_TRUE(vehicle.companion_locked_out());
    }

    // the vehicle lands and disarms, then a person arms it again
    void disarm()
    {
        hal.util->set_soft_armed(false);
        advance_ms(100);
    }
    void arm()
    {
        hal.util->set_soft_armed(true);
        advance_ms(100);
    }

    // Vortex F-19 (S-112): a request that must be refused because the pilot
    // or the station has control. Returns the session number of the
    // waiting request
    uint32_t expect_pilot_has_control()
    {
        Reason deny = Reason::NONE;
        uint32_t waiting_session = 0;
        EXPECT_FALSE(vehicle.request_authority(deny, waiting_session));
        EXPECT_EQ(deny, Reason::PILOT_HAS_CONTROL);
        EXPECT_NE(waiting_session, 0U);
        EXPECT_EQ(vehicle.state(), State::RELEASED);
        EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
        EXPECT_TRUE(vehicle.status().pilot_has_control);
        EXPECT_TRUE(vehicle.status().request_waiting);
        EXPECT_EQ(vehicle.status().session, waiting_session);
        EXPECT_EQ(vehicle.latch(), Latch::NONE);
        return waiting_session;
    }

    // the pilot or the station selects a mode while the vehicle is
    // disarmed, then a person arms: that is not "pilot has control" (S-112)
    void start_in(uint8_t mode, ModeReason reason)
    {
        hal.util->set_soft_armed(false);
        advance_ms(50);
        vehicle.set_mode(mode, reason);
        advance_ms(50);
        hal.util->set_soft_armed(true);
        advance_ms(50);
    }

    // Vortex F-19 (status fault): a disarm after a landing ends the waiting
    // request. It is a normal end of a flight: the reason of the status
    // does not change
    void expect_landing_disarm_keeps_the_reason(AP_Arming::Method method)
    {
        grant();
        vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        advance_with_heartbeat_ms(50);
        session = expect_pilot_has_control();
        const uint16_t changes = vehicle.status().change_count;
        vehicle.last_disarm = method;
        disarm();
        EXPECT_FALSE(vehicle.status().pilot_has_control);
        EXPECT_FALSE(vehicle.status().request_waiting);
        EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
        EXPECT_EQ(vehicle.state(), State::RELEASED);
        EXPECT_EQ(vehicle.latch(), Latch::NONE);
        // the end of the request and of the state goes to the companion
        EXPECT_GT(vehicle.status().change_count, changes);
        // on the ground the companion gets the authority
        grant();
        EXPECT_EQ(vehicle.reason(), Reason::GRANTED);
    }

    // refused setpoints or commands at an interval
    void reject(uint8_t count, uint32_t interval_ms, Result why = Result::INVALID)
    {
        for (uint8_t i = 0; i < count; i++) {
            if (i > 0) {
                advance_with_heartbeat_ms(interval_ms);
            }
            vehicle.note_rejected(why);
        }
    }

    void reconfigure()
    {
        vehicle.set_config(config);
    }

    // Vortex F-19 (lock-out fault, S-101): the DDS client does not run. No
    // event sets a latch and nothing locks the companion out. At the end
    // the cut-off channel 7 is high
    void expect_no_lock_out()
    {
        // a failsafe while armed: the request of the mode, and the mode change
        vehicle.note_mode_request(MODE_RTL, ModeReason::RADIO_FAILSAFE);
        EXPECT_FALSE(vehicle.companion_locked_out());
        vehicle.set_mode(MODE_RTL, ModeReason::BATTERY_FAILSAFE);
        advance_ms(50);
        EXPECT_EQ(vehicle.latch(), Latch::NONE);
        EXPECT_FALSE(vehicle.companion_locked_out());

        // a failsafe mode change that only the watchdog sees
        vehicle.mode = MODE_LAND;
        vehicle.mode_reason = ModeReason::EKF_FAILSAFE;
        advance_ms(50);
        EXPECT_EQ(vehicle.latch(), Latch::NONE);

        // a crash event, and bad data
        vehicle.crash_count++;
        advance_ms(50);
        reject(10, 40);
        advance_ms(50);
        EXPECT_EQ(vehicle.latch(), Latch::NONE);
        EXPECT_FALSE(vehicle.companion_locked_out());

        // a cut-off channel that is high
        config.rc_cutoff_channel = 7;
        vehicle.rc_pwm[6] = 1900;
        reconfigure();
        advance_ms(50);
        EXPECT_FALSE(vehicle.companion_locked_out());
        EXPECT_EQ(vehicle.latch(), Latch::NONE);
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
    const uint32_t first_session = session;
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.status().change_count, changes);
    // Vortex F-19: each accepted request makes a new session
    EXPECT_NE(session, first_session);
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

    // a heartbeat with no session number is not a heartbeat
    beat();
    advance_ms(20000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_FALSE(vehicle.status().heartbeat_seen);

    // but once it has sent one with the session number, it must keep sending them
    session = vehicle.status().session;
    beat();
    advance_ms(4900);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    advance_ms(200);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    // Vortex F-19 (S-81): the vehicle is armed, so the latch is set
    EXPECT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);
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
    EXPECT_FALSE(vehicle.request_authority(deny, session));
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
    EXPECT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);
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
    // the mode request of the loss action does not change the reasons
    advance_ms(500);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);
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
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    // Vortex F-19 (decision Q-13): no latch while the vehicle is disarmed
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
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

// Vortex F-19 (S-81): inverted by design. Before F-19 a new request after
// a heartbeat loss gave the authority back in the same flight.
TEST_F(Authority, AuthorityIsRefusedAfterHeartbeatLossUntilDisarm)
{
    grant();
    advance_ms(5100);
    ASSERT_EQ(vehicle.state(), State::RELEASED);

    // the companion coming back to life is not enough
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.check_authority(), Result::NO_AUTHORITY);

    // and a new request is refused in this flight
    expect_latched();
    EXPECT_EQ(vehicle.state(), State::RELEASED);

    // after the disarm the companion can ask again
    disarm();
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    arm();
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
        ModeReason::FAILSAFE, ModeReason::CRASH_FAILSAFE, ModeReason::DEADRECKON_FAILSAFE,
    };
    for (const ModeReason failsafe : failsafes) {
        // Vortex F-19 (S-112): the station selects the guided mode before the arm
        start_in(MODE_GUIDED, ModeReason::GCS_COMMAND);
        grant();
        vehicle.set_mode(MODE_RTL, failsafe);
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.state(), State::RELEASED) << "failsafe " << unsigned(failsafe);
        EXPECT_EQ(vehicle.reason(), Reason::FAILSAFE_MODE_CHANGE) << "failsafe " << unsigned(failsafe);
        // Vortex F-19 (S-81): the latch stays until the disarm
        EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE) << "failsafe " << unsigned(failsafe);
        disarm();
        EXPECT_EQ(vehicle.latch(), Latch::NONE) << "failsafe " << unsigned(failsafe);
        arm();
    }
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, CompanionOwnModeChangeKeepsAuthority)
{
    grant();
    vehicle.set_mode(MODE_LAND, ModeReason::DDS_COMMAND);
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

// Vortex F-19 (EC-12, decision C-5): inverted by design. Before F-19 a
// change into the guided mode by the station kept the authority.
// Vortex F-19 (owner ruling S-112): the last part is inverted by design.
// Before S-112 the companion got the authority again at once.
TEST_F(Authority, StationChangeIntoGuidedRevokes)
{
    start_in(MODE_LOITER, ModeReason::RC_COMMAND);
    grant();
    // the ground station selects the guided mode: the station has the vehicle
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::GCS_MODE_CHANGE);
    // no latch
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    // inverted by design (S-112): the request waits for the handover. The
    // selection of the guided mode came before the request: it does not
    // grant the request
    session = expect_pilot_has_control();
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    // the station selects the guided mode again: the handover
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED);
}

// Vortex F-19 (S-112): mode changes while the vehicle is disarmed. While it
// is armed a mode change of the pilot gives "pilot has control"
TEST_F(Authority, ModeChangeBeforeGrantDoesNotCount)
{
    hal.util->set_soft_armed(false);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(200);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(200);
    hal.util->set_soft_armed(true);
    advance_ms(50);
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
    start_in(MODE_LOITER, ModeReason::RC_COMMAND);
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
    start_in(MODE_LOITER, ModeReason::RC_COMMAND);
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

// Vortex F-19 (EC-12, decision C-5): inverted by design. Before F-19 the
// pilot's selection of the guided mode kept the authority.
TEST_F(Authority, PilotSelectingGuidedAgainRevokes)
{
    grant();
    vehicle.set_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

// Vortex F-19 (S-81): inverted by design. Before F-19 a request right
// after the loss action gave the authority back.
TEST_F(Authority, AuthorityRequestedRightAfterTheLossActionIsRefused)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    grant();
    advance_ms(5100);
    ASSERT_EQ(vehicle.state(), State::RELEASED);
    ASSERT_EQ(vehicle.mode, MODE_RTL);

    expect_latched();
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
}

// Vortex F-19 (owner ruling S-112): inverted by design. Before S-112 a request
// right after a mode change of the pilot gave the authority.
TEST_F(Authority, AuthorityRequestedRightAfterAPilotModeChangeIsRefused)
{
    // the pilot changes mode, and the companion asks for authority before
    // the watchdog has run
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    session = expect_pilot_has_control();
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
}

TEST_F(Authority, AuthorityRequestedAfterAModeChangeOnTheGroundIsKept)
{
    // the same while the vehicle is disarmed: the pilot has no control to keep
    hal.util->set_soft_armed(false);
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
    // the end of a mission is not a failsafe: no latch
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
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
    ASSERT_TRUE(vehicle.queue_arm_request(true));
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
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
}

TEST_F(Authority, DisarmRequestIsCarriedOut)
{
    grant();
    bool result = false;
    ASSERT_TRUE(vehicle.queue_arm_request(false));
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
    ASSERT_TRUE(vehicle.queue_arm_request(true));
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
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.arm_calls, 0);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
}

TEST_F(Authority, OnlyOneArmRequestAtATime)
{
    grant();
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    EXPECT_FALSE(vehicle.queue_arm_request(true));
    advance_with_heartbeat_ms(50);
    bool result = false;
    ASSERT_TRUE(vehicle.take_arm_result(result));
    // and the next one is accepted again
    EXPECT_TRUE(vehicle.queue_arm_request(false));
}

TEST_F(Authority, AbandonedArmRequestIsNotCarriedOut)
{
    grant();
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    vehicle.abandon_arm_request();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.arm_calls, 0);
    bool result = false;
    EXPECT_FALSE(vehicle.take_arm_result(result));
    // a new request starts from a clean slate
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.arm_calls, 1);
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
    // Vortex F-19 (owner ruling S-112): inverted by design. Before S-112 a
    // deliberate command took the authority back here. Now it waits for
    // the handover: the pilot selects the guided mode after it
    EXPECT_EQ(vehicle.check_authority(true), Result::NO_AUTHORITY);
    EXPECT_TRUE(vehicle.status().request_waiting);
    vehicle.set_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    advance_ms(50);
    ASSERT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED);

    // the cut-off switch goes on and off again
    ASSERT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    vehicle.rc_pwm[6] = 1900;
    advance_ms(50);
    vehicle.rc_pwm[6] = 1100;
    advance_ms(50);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);

    // the heartbeat is lost
    ASSERT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    session = vehicle.status().session;
    beat();
    advance_ms(5100);
    ASSERT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);
    // Vortex F-19 (S-81): the latch is set, so a service call also does
    // not take the authority back
    EXPECT_EQ(vehicle.check_authority(true), Result::NO_AUTHORITY);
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

    beat();
    vehicle.note_setpoint(Setpoint::TRAJECTORY, true);
    advance_ms(250);
    AP_ExternalControl::Status status = vehicle.status();
    EXPECT_EQ(status.setpoint_age_ms, 250U);
    EXPECT_EQ(status.heartbeat_age_ms, 250U);
    EXPECT_EQ(status.setpoint_type, Setpoint::TRAJECTORY);
    EXPECT_EQ(status.last_result, Result::ACCEPTED);
    EXPECT_EQ(status.accepted_count, 1U);
    EXPECT_EQ(status.latch_reason, Latch::NONE);
    EXPECT_EQ(status.session, session);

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
    // the companion keeps sending, but everything it sends is refused.
    // (NOT_READY: ten INVALID results would set the bad-data latch.)
    for (uint8_t i = 0; i < 12; i++) {
        vehicle.note_rejected(Result::NOT_READY);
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

// Vortex F-19 (EC-13): inverted by design for the failsafe disarms. Only
// the companion's own disarm and the disarm after a landing leave the
// authority alone. See AutopilotDisarmReleases.
TEST_F(Authority, CompanionAndLandedDisarmsKeepAuthority)
{
    const AP_Arming::Method methods[] = {
        AP_Arming::Method::DDS,
        AP_Arming::Method::LANDED,
        AP_Arming::Method::DISARMDELAY,
        AP_Arming::Method::AUTOLANDED,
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

// ---------------------------------------------------------------------------
// Vortex F-19 (EC-13): each other disarm takes authority away
// ---------------------------------------------------------------------------

TEST_F(Authority, AutopilotDisarmReleases)
{
    const AP_Arming::Method methods[] = {
        AP_Arming::Method::BATTERYFAILSAFE,
        AP_Arming::Method::RADIOFAILSAFE,
        AP_Arming::Method::EKFFAILSAFE,
        AP_Arming::Method::SCRIPTING,
        AP_Arming::Method::UNKNOWN,
    };
    for (const auto method : methods) {
        vehicle.last_disarm = method;
        grant();
        advance_with_heartbeat_ms(100);
        hal.util->set_soft_armed(false);
        advance_with_heartbeat_ms(100);
        EXPECT_EQ(vehicle.state(), State::RELEASED) << "method " << unsigned(method);
        EXPECT_EQ(vehicle.reason(), Reason::AUTOPILOT_DISARM) << "method " << unsigned(method);
        EXPECT_EQ(vehicle.latch(), Latch::NONE) << "method " << unsigned(method);
        arm();
    }
}

// ---------------------------------------------------------------------------
// Vortex F-19 (S-81, S-103): the trust latch
// ---------------------------------------------------------------------------

TEST_F(Authority, LatchAfterHeartbeatTimeoutUntilDisarm)
{
    grant();
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_FALSE(vehicle.companion_locked_out());
    advance_ms(5100);
    ASSERT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);

    // the latch stays for the remainder of the flight
    advance_with_heartbeat_ms(60000, 1000);
    EXPECT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);
    expect_latched();
    EXPECT_FALSE(vehicle.companion_flight_allowed());

    disarm();
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_FALSE(vehicle.companion_locked_out());
    grant();
    EXPECT_TRUE(vehicle.companion_flight_allowed());
}

TEST_F(Authority, NoLatchWhileDisarmed)
{
    disarm();
    grant();
    advance_ms(5100);
    ASSERT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    // a companion that starts again on the ground gets the authority
    grant();

    // bad data on the ground does not latch
    reject(30, 50);
    advance_with_heartbeat_ms(100);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    // a lost link on the ground releases, with no latch
    vehicle.note_link_lost();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(Authority, LatchAfterEachFailsafeReason)
{
    const ModeReason failsafes[] {
        ModeReason::RADIO_FAILSAFE, ModeReason::BATTERY_FAILSAFE, ModeReason::GCS_FAILSAFE,
        ModeReason::EKF_FAILSAFE, ModeReason::GPS_GLITCH, ModeReason::FENCE_BREACHED,
        ModeReason::TERRAIN_FAILSAFE, ModeReason::AVOIDANCE, ModeReason::TERMINATE,
        ModeReason::CRASH_FAILSAFE, ModeReason::VTOL_FAILED_TRANSITION, ModeReason::VTOL_FAILED_TAKEOFF,
        ModeReason::FAILSAFE, ModeReason::DEADRECKON_FAILSAFE, ModeReason::MODE_TAKEOFF_FAILSAFE,
    };
    for (const ModeReason failsafe : failsafes) {
        vehicle.set_mode(MODE_GUIDED, ModeReason::DDS_COMMAND);
        advance_ms(50);
        grant();
        vehicle.note_setpoint(Setpoint::VELOCITY, true);
        vehicle.set_mode(MODE_RTL, failsafe);
        // the latch is set at once, before the watchdog runs
        EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE) << "failsafe " << unsigned(failsafe);
        EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY) << "failsafe " << unsigned(failsafe);
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.state(), State::RELEASED) << "failsafe " << unsigned(failsafe);
        EXPECT_EQ(vehicle.reason(), Reason::FAILSAFE_MODE_CHANGE) << "failsafe " << unsigned(failsafe);
        expect_latched();
        disarm();
        EXPECT_EQ(vehicle.latch(), Latch::NONE) << "failsafe " << unsigned(failsafe);
        arm();
    }
    // the failsafe has the vehicle: the authority code never asks for a hold
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, FailsafeIntoGuidedReleasesAndLatches)
{
    // a fence action that selects the guided mode (EC-07)
    grant();
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    vehicle.set_mode(MODE_GUIDED, ModeReason::FENCE_BREACHED);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::FAILSAFE_MODE_CHANGE);
    EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE);
    EXPECT_EQ(vehicle.hold_calls, 0);
    // the stream of the companion does not move the target of the fence action
    for (uint8_t i = 0; i < 20; i++) {
        EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
        advance_with_heartbeat_ms(50);
    }
    EXPECT_EQ(vehicle.velocity_calls, 0);
}

TEST_F(Authority, FailsafeLatchesWithoutAuthority)
{
    vehicle.set_mode(MODE_RTL, ModeReason::BATTERY_FAILSAFE);
    advance_ms(50);
    EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE);
    expect_latched();
    EXPECT_EQ(vehicle.state(), State::RELEASED);
}

TEST_F(Authority, FailsafeWhileDisarmedDoesNotLatch)
{
    disarm();
    grant();
    vehicle.set_mode(MODE_RTL, ModeReason::RADIO_FAILSAFE);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(Authority, FailedFailsafeModeRequestLatches)
{
    grant();
    // the vehicle asks for a failsafe mode and the mode change fails
    vehicle.note_mode_request(MODE_RTL, ModeReason::RADIO_FAILSAFE);
    EXPECT_TRUE(vehicle.companion_locked_out());
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::FAILSAFE_MODE_CHANGE);
    EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE);
}

TEST_F(Authority, FailsafeModeChangeSeenOnlyByTheWatchdogLatches)
{
    // a vehicle that does not call note_mode_request()
    grant();
    vehicle.mode = MODE_RTL;
    vehicle.mode_reason = ModeReason::EKF_FAILSAFE;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE);
}

TEST_F(Authority, PilotModeChangeDoesNotLatch)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    // a stream that continues is refused, and it is not bad data
    for (uint8_t i = 0; i < 30; i++) {
        EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
        advance_with_heartbeat_ms(50);
    }
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    // Vortex F-19 (owner ruling S-112): inverted by design. Before S-112 the
    // companion got the authority again here. Now its request waits
    session = expect_pilot_has_control();
    // the stream is not a request: no text for it
    EXPECT_EQ(vehicle.request_texts, 1);
}

TEST_F(Authority, GcsModeChangeDoesNotLatch)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.reason(), Reason::GCS_MODE_CHANGE);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    // inverted by design (S-112), as above
    session = expect_pilot_has_control();
}

TEST_F(Authority, SetpointTimeoutDoesNotLatch)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(600);
    ASSERT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_FALSE(vehicle.companion_locked_out());
}

TEST_F(Authority, PilotModeRequestThatFailsReleases)
{
    // EC-12: the pilot's switch asks for a mode that the vehicle cannot enter
    grant();
    vehicle.note_mode_request(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

// Vortex F-19 (S-112): the request of the pilot is on the ground. While the
// vehicle is armed it gives "pilot has control" (see the S-112 tests)
TEST_F(Authority, ModeRequestOfThePilotBeforeTheGrantDoesNotCount)
{
    hal.util->set_soft_armed(false);
    vehicle.note_mode_request(MODE_LOITER, ModeReason::RC_COMMAND);
    grant();
    hal.util->set_soft_armed(true);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, CrashDisarmLatchesUntilTheNextFlight)
{
    grant();
    advance_with_heartbeat_ms(100);
    vehicle.last_disarm = AP_Arming::Method::CRASH;
    hal.util->set_soft_armed(false);
    advance_with_heartbeat_ms(100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::AUTOPILOT_DISARM);
    EXPECT_EQ(vehicle.latch(), Latch::CRASH);

    // the latch does not end on the ground, and the companion cannot arm
    advance_with_heartbeat_ms(30000, 1000);
    EXPECT_EQ(vehicle.latch(), Latch::CRASH);
    expect_latched();
    bool result = true;
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
    EXPECT_EQ(vehicle.arm_calls, 0);

    // a person arms the next flight: that flight is a normal flight
    vehicle.last_disarm = AP_Arming::Method::LANDED;
    arm();
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    grant();
}

TEST_F(Authority, ParachuteDisarmLatchesUntilTheNextFlight)
{
    vehicle.last_disarm = AP_Arming::Method::PARACHUTE_RELEASE;
    disarm();
    EXPECT_EQ(vehicle.latch(), Latch::CRASH);
    expect_latched();
    arm();
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(Authority, ParachuteReleaseWithoutDisarmLatches)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    // the crash event counter of the vehicle goes up, the motors stay armed
    vehicle.crash_count = 1;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.latch(), Latch::CRASH);
    EXPECT_EQ(vehicle.hold_calls, 0);

    // the disarm that follows does not end the crash latch
    disarm();
    EXPECT_EQ(vehicle.latch(), Latch::CRASH);
    arm();
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(Authority, CrashLatchReplacesAnotherLatch)
{
    grant();
    advance_ms(5100);
    ASSERT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);
    vehicle.last_disarm = AP_Arming::Method::CRASH;
    disarm();
    EXPECT_EQ(vehicle.latch(), Latch::CRASH);
}

TEST_F(Authority, TenBadInFiveSecondsLatch)
{
    grant();
    reject(9, 400);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    advance_with_heartbeat_ms(400);
    vehicle.note_rejected(Result::INVALID);
    // the latch is set at once, in the thread of the caller
    EXPECT_EQ(vehicle.latch(), Latch::BAD_DATA);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);
    // the watchdog does the release
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::BAD_DATA);
    expect_latched();
    disarm();
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

// Vortex F-19 (owner ruling S-113): inverted by design for UNSUPPORTED and
// DENIED. Before S-113 they were bad data (decision Q-12). Only INVALID is
// bad data now: a refusal from the state of the vehicle is not
TEST_F(Authority, OnlyInvalidIsBadData)
{
    grant();
    for (const Result why : { Result::UNSUPPORTED, Result::DENIED, Result::NOT_READY, Result::NO_AUTHORITY }) {
        reject(30, 50, why);
        EXPECT_EQ(vehicle.latch(), Latch::NONE) << "result " << unsigned(why);
        EXPECT_EQ(vehicle.state(), State::ACTIVE) << "result " << unsigned(why);
    }
    reject(10, 100, Result::INVALID);
    EXPECT_EQ(vehicle.latch(), Latch::BAD_DATA);
}

TEST_F(Authority, NineBadInFiveSecondsDoNotLatch)
{
    grant();
    reject(9, 100);
    advance_with_heartbeat_ms(6000);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, TenBadInSixSecondsDoNotLatch)
{
    grant();
    // 9 intervals of 700 ms: the first and the tenth result are 6.3 s apart
    reject(30, 700);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, NoAuthorityRefusalsAreNotBadData)
{
    grant();
    reject(40, 50, Result::NO_AUTHORITY);
    reject(40, 50, Result::NOT_READY);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, BadDataCountStartsAgainAtEachArm)
{
    grant();
    reject(9, 100);
    disarm();
    arm();
    advance_with_heartbeat_ms(100);
    reject(9, 100);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(Authority, BadDataLatchDoesTheLossAction)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    grant();
    reject(10, 100);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::BAD_DATA);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    EXPECT_EQ(vehicle.hold_calls, 0);
    // the mode request of the loss action does not change the latch reason
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.latch(), Latch::BAD_DATA);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(Authority, MalformedSetpointsAreBadData)
{
    grant();
    for (uint8_t i = 0; i < 10; i++) {
        EXPECT_EQ(vehicle.companion_malformed(), Result::INVALID);
        advance_with_heartbeat_ms(40);
    }
    EXPECT_EQ(vehicle.latch(), Latch::BAD_DATA);
    EXPECT_EQ(vehicle.companion_malformed(), Result::NO_AUTHORITY);
}

// Vortex F-19 (implicit authority fault): the request check comes before
// the authority step
TEST_F(Authority, MalformedRequestNeverTakesImplicitAuthority)
{
    config.implicit_authority = true;
    reconfigure();
    // a value that the converter refused, a command that is not known, a
    // parameter that is not finite, a take-off height out of range
    EXPECT_EQ(vehicle.companion_malformed(), Result::INVALID);
    EXPECT_EQ(vehicle.companion_malformed(Result::UNSUPPORTED), Result::UNSUPPORTED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND, NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, -5), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 2.0e6f), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command(99)), Result::UNSUPPORTED);
    EXPECT_EQ(vehicle.status().last_result, Result::UNSUPPORTED);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::NONE);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.takeoff_calls, 0);

    // without authority INVALID is not bad data
    for (uint8_t i = 0; i < 12; i++) {
        EXPECT_EQ(vehicle.companion_malformed(), Result::INVALID);
    }
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.state(), State::RELEASED);

    // a correct command takes the implicit authority, as before
    EXPECT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, MalformedRequestMakesNoWaitingRequest)
{
    config.implicit_authority = true;
    reconfigure();
    ASSERT_EQ(vehicle.check_authority(false), Result::ACCEPTED);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(50);
    ASSERT_TRUE(vehicle.status().pilot_has_control);

    EXPECT_EQ(vehicle.companion_malformed(), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD, NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command(99)), Result::UNSUPPORTED);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.request_texts, 0);
    EXPECT_EQ(vehicle.state(), State::RELEASED);

    // a correct deliberate command waits, as before (S-112)
    EXPECT_EQ(vehicle.check_authority(true), Result::NO_AUTHORITY);
    EXPECT_TRUE(vehicle.status().request_waiting);
}

TEST_F(Authority, MalformedRequestWhileLockedOutIsNoAuthority)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1900;
    advance_ms(50);
    EXPECT_EQ(vehicle.companion_malformed(), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command(99)), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::LAND, NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(Authority, LatchRefusesRequestWithReasonLatched)
{
    vehicle.set_mode(MODE_RTL, ModeReason::GCS_FAILSAFE);
    advance_ms(50);
    const uint32_t rejected = vehicle.status().rejected_count;
    expect_latched();
    EXPECT_EQ(vehicle.status().session, 0U);
    EXPECT_GT(vehicle.status().rejected_count, rejected);
}

TEST_F(Authority, LatchRefusesImplicitAuthority)
{
    config.implicit_authority = true;
    reconfigure();
    ASSERT_EQ(vehicle.check_authority(), Result::ACCEPTED);
    vehicle.set_mode(MODE_RTL, ModeReason::BATTERY_FAILSAFE);
    advance_ms(50);
    ASSERT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.check_authority(true), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    disarm();
    arm();
    EXPECT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
}

TEST_F(Authority, LatchChangesTheStatusOneTime)
{
    const uint16_t changes = vehicle.status().change_count;
    vehicle.set_mode(MODE_RTL, ModeReason::BATTERY_FAILSAFE);
    advance_ms(500);
    // a second failsafe does not count again
    vehicle.set_mode(MODE_LAND, ModeReason::EKF_FAILSAFE);
    advance_ms(500);
    EXPECT_EQ(vehicle.status().change_count, uint16_t(changes + 1));
    disarm();
    EXPECT_EQ(vehicle.status().change_count, uint16_t(changes + 2));
}

TEST_F(Authority, LinkLostReleasesAndLatches)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(100);
    vehicle.note_link_lost();
    // the event only sets a flag: the watchdog acts on it
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.latch(), Latch::LINK_LOST);
    // the loss action (hold) is done one time
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, LinkLostWithoutAuthorityDoesNothing)
{
    vehicle.note_link_lost();
    advance_ms(200);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.hold_calls, 0);
    // the old event does not act on a later grant
    grant();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

// Vortex F-19 (latch fault, S-81): the RC cut-off and a failure of the
// companion in the same cycle. The cut-off wins: no loss action. The latch
// of the failure is still set
class CutoffInOneCycle : public Authority
{
protected:
    void SetUp() override
    {
        Authority::SetUp();
        config.rc_cutoff_channel = 7;
        config.loss_action = LossAction::RTL;
        // no stage 1: each hold in these tests is the hold of the cut-off
        config.setpoint_timeout_ms = 0;
        reconfigure();
        vehicle.rc_pwm[6] = 1100;
        advance_ms(50);
        grant();
        vehicle.note_setpoint(Setpoint::VELOCITY, true);
        advance_with_heartbeat_ms(100);
    }

    // the cut-off, then one run of the watchdog
    void cutoff_and_update()
    {
        vehicle.rc_pwm[6] = 1900;
        advance_ms(50);
    }

    // the cut-off released the authority, with its own hold and no loss
    // action. The latch stays after the cut-off goes off, until the disarm
    void expect_cutoff_and_latch(Latch latch)
    {
        EXPECT_EQ(vehicle.state(), State::RELEASED);
        EXPECT_EQ(vehicle.reason(), Reason::RC_CUTOFF);
        EXPECT_EQ(vehicle.latch(), latch);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        EXPECT_EQ(vehicle.land_calls, 0);
        EXPECT_EQ(vehicle.hold_calls, 1);
        EXPECT_EQ(vehicle.mode, MODE_GUIDED);
        vehicle.rc_pwm[6] = 1100;
        advance_ms(50);
        expect_latched();
        disarm();
        EXPECT_EQ(vehicle.latch(), Latch::NONE);
    }
};

TEST_F(CutoffInOneCycle, LinkLossKeepsItsLatch)
{
    vehicle.note_link_lost();
    cutoff_and_update();
    expect_cutoff_and_latch(Latch::LINK_LOST);
}

TEST_F(CutoffInOneCycle, BadDataKeepsItsLatch)
{
    // nine bad results, then the cut-off and the tenth in one cycle
    reject(9, 100);
    ASSERT_EQ(vehicle.latch(), Latch::NONE);
    vehicle.note_rejected(Result::INVALID);
    cutoff_and_update();
    expect_cutoff_and_latch(Latch::BAD_DATA);
}

TEST_F(CutoffInOneCycle, HeartbeatLossKeepsItsLatch)
{
    // the last heartbeat came at the end of SetUp(). 5000 ms after it the
    // limit is not passed yet. It passes in the cycle of the cut-off
    advance_ms(5000);
    ASSERT_EQ(vehicle.state(), State::ACTIVE);
    cutoff_and_update();
    expect_cutoff_and_latch(Latch::HEARTBEAT_TIMEOUT);
}

TEST_F(CutoffInOneCycle, CutoffAloneSetsNoLatch)
{
    cutoff_and_update();
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::RC_CUTOFF);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (EC-18): the session number and the heartbeat counter
// ---------------------------------------------------------------------------

TEST_F(Authority, SessionChangesAtEachGrant)
{
    grant();
    const uint32_t first = session;
    grant();
    const uint32_t second = session;
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    grant();
    EXPECT_NE(first, second);
    EXPECT_NE(second, session);
    EXPECT_NE(first, session);
    EXPECT_EQ(vehicle.status().session, session);
}

TEST_F(Authority, SessionIsNeverZero)
{
    EXPECT_EQ(vehicle.status().session, 0U);
    for (uint32_t i = 0; i < 70000; i++) {
        Reason deny;
        uint32_t s = 0;
        ASSERT_TRUE(vehicle.request_authority(deny, s));
        ASSERT_NE(s, 0U);
        ASSERT_NE(s & 0xFFFFU, 0U);
    }
}

TEST_F(Authority, HeartbeatWithWrongSessionDoesNotFeed)
{
    grant();
    session += 1;
    advance_with_heartbeat_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_FALSE(vehicle.status().heartbeat_seen);
}

TEST_F(Authority, HeartbeatWithZeroSessionDoesNotFeed)
{
    grant();
    session = 0;
    advance_with_heartbeat_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_FALSE(vehicle.status().heartbeat_seen);
}

TEST_F(Authority, HeartbeatOfAnOldGrantDoesNotFeed)
{
    // a companion process that started again asks for authority. The
    // heartbeats of the old process continue with the old session number
    grant();
    const uint32_t old_session = session;
    advance_with_heartbeat_ms(1000);
    grant();
    session = old_session;
    advance_with_heartbeat_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
}

TEST_F(Authority, HeartbeatWithSameCounterDoesNotFeed)
{
    grant();
    // the same message again and again
    for (uint16_t i = 0; i < 98; i++) {
        vehicle.heartbeat(session, 7);
        advance_ms(50);
    }
    // the first one counted, 4.9 s before now
    EXPECT_TRUE(vehicle.status().heartbeat_seen);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    for (uint16_t i = 0; i < 4; i++) {
        vehicle.heartbeat(session, 7);
        advance_ms(50);
    }
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (EC-24): the RC cut-off has hysteresis
// ---------------------------------------------------------------------------

TEST_F(Authority, CutoffHysteresis)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1100;
    grant();
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.reason(), Reason::RC_CUTOFF);

    // between the two values the switch keeps its state: on
    vehicle.rc_pwm[6] = 1600;
    advance_with_heartbeat_ms(200);
    EXPECT_TRUE(vehicle.status().rc_cutoff);
    EXPECT_TRUE(vehicle.companion_locked_out());
    Reason deny;
    uint32_t s;
    EXPECT_FALSE(vehicle.request_authority(deny, s));
    EXPECT_EQ(deny, Reason::RC_CUTOFF);

    // at the low value it goes off
    vehicle.rc_pwm[6] = 1500;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.status().rc_cutoff);

    // between the two values the switch keeps its state: off
    vehicle.rc_pwm[6] = 1690;
    advance_with_heartbeat_ms(200);
    EXPECT_FALSE(vehicle.status().rc_cutoff);
    grant();
}

TEST_F(Authority, CutoffKeepsItsStateWithoutRcInput)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1900;
    advance_ms(50);
    ASSERT_TRUE(vehicle.companion_locked_out());

    // the receiver stops: no value
    vehicle.rc_pwm[6] = 0;
    advance_ms(500);
    EXPECT_TRUE(vehicle.companion_locked_out());

    // the receiver gives a failsafe value, and the vehicle has an RC failsafe
    vehicle.rc_valid = false;
    vehicle.rc_pwm[6] = 1000;
    advance_ms(500);
    EXPECT_TRUE(vehicle.companion_locked_out());
    Reason deny;
    uint32_t s;
    EXPECT_FALSE(vehicle.request_authority(deny, s));
    EXPECT_EQ(deny, Reason::RC_CUTOFF);

    // the pilot is back and the switch is low
    vehicle.rc_valid = true;
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_locked_out());
}

// ---------------------------------------------------------------------------
// Vortex F-19: arming for the companion
// ---------------------------------------------------------------------------

TEST_F(Authority, AbandonedArmResultIsNotGivenToTheNextRequest)
{
    // EC-16: while the main thread arms for request 1, the other thread
    // gives up and queues request 2 (a disarm)
    grant();
    vehicle.arm_works = true;
    vehicle.abandon_inside_arm = true;
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.arm_calls, 1);
    // request 2 has no result yet: the result "true" was for request 1
    bool result = false;
    EXPECT_FALSE(vehicle.take_arm_result(result));
    EXPECT_EQ(vehicle.disarm_calls, 0);
    // the main thread then does request 2
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.disarm_calls, 1);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_TRUE(result);
}

TEST_F(Authority, CompanionArmHasTheChecksAndTheMethodDds)
{
    grant();
    EXPECT_EQ(vehicle.companion_arm(true), Result::ACCEPTED);
    EXPECT_EQ(vehicle.last_arm_method, AP_Arming::Method::DDS);
    EXPECT_TRUE(vehicle.last_arm_checks);

    vehicle.arm_works = false;
    EXPECT_EQ(vehicle.companion_arm(true), Result::DENIED);
}

TEST_F(Authority, CompanionDisarmOnlyWhenLanded)
{
    grant();
    vehicle.is_landed = false;
    EXPECT_EQ(vehicle.companion_arm(false), Result::DENIED);
    EXPECT_EQ(vehicle.disarm_calls, 0);
    vehicle.is_landed = true;
    EXPECT_EQ(vehicle.companion_arm(false), Result::ACCEPTED);
    EXPECT_EQ(vehicle.disarm_calls, 1);
}

TEST_F(Authority, CompanionArmNeverTakesAuthority)
{
    EXPECT_EQ(vehicle.companion_arm(true), Result::NO_AUTHORITY);
    config.implicit_authority = true;
    reconfigure();
    EXPECT_EQ(vehicle.companion_arm(true), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.arm_calls, 0);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (S-90, S-105): the pre-arm check of the cut-off channel
// ---------------------------------------------------------------------------

TEST_F(Authority, PrearmNeedsTheCutoffChannel)
{
    char text[50] {};
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Companion cut-off not set (DDS_RC_CUT_CH)");

    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1100;
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

// Vortex F-19 (pre-arm fault): the receiver must give the cut-off channel
TEST_F(Authority, PrearmNeedsInputOnTheCutoffChannel)
{
    char text[50] {};
    config.rc_cutoff_channel = 7;
    reconfigure();

    // the receiver gives no value on the channel
    vehicle.rc_pwm[6] = 0;
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Companion cut-off channel has no input");
    EXPECT_LT(strlen(text), 50U - strlen("PreArm: "));
    vehicle.rc_pwm[6] = 799;
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));

    // the lowest value of a receiver input, and a normal value
    vehicle.rc_pwm[6] = 800;
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
    vehicle.rc_pwm[6] = 1100;
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));

    // a channel that the receiver does not have
    config.rc_cutoff_channel = 17;
    reconfigure();
    text[0] = 0;
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Companion cut-off channel has no input");

    // an airframe with no RC receiver by design has no cut-off input to check
    config.no_rc_by_design = true;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

TEST_F(Authority, PrearmPassesWithNoRcByDesign)
{
    char text[50] {};
    config.no_rc_by_design = true;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

TEST_F(Authority, PrearmPassesWhenCompanionIsOff)
{
    char text[50] {};
    config.companion_enabled = false;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

// Vortex F-19 (lock-out fault, owner ruling S-101): DDS is not enabled. No
// event sets a latch and the companion is never locked out. The gripper of
// the companion's MAVLink link stays open on such an airframe
TEST_F(Authority, NoLockOutWithDdsNotEnabled)
{
    config.companion_enabled = false;
    config.companion_running = false;
    reconfigure();
    expect_no_lock_out();
}

// Vortex F-19 (lock-out fault, owner ruling S-101): DDS_ENABLE is set but
// the DDS client did not start. Companion control is on for the pre-arm
// check (S-90), but no companion can connect: no latch and no lock-out
TEST_F(Authority, NoLockOutWhenTheDdsClientDidNotStart)
{
    config.companion_enabled = true;
    config.companion_running = false;
    reconfigure();
    expect_no_lock_out();

    // the client runs: the cut-off and a failsafe lock the companion out
    config.companion_running = true;
    reconfigure();
    EXPECT_TRUE(vehicle.companion_locked_out());
    vehicle.rc_pwm[6] = 1100;
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_locked_out());
    vehicle.note_mode_request(MODE_RTL, ModeReason::RADIO_FAILSAFE);
    EXPECT_TRUE(vehicle.companion_locked_out());
    EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (S-80): the front door. One set of checks for each link
// ---------------------------------------------------------------------------

class FrontDoor : public Authority
{
protected:
    void SetUp() override
    {
        Authority::SetUp();
        vehicle.limits_set = true;
        vehicle.is_landed = false;
        grant();
    }

    AP_ExternalControl::TrajectorySetpoint position(float north, float east, float down)
    {
        AP_ExternalControl::TrajectorySetpoint sp {};
        sp.use_position = true;
        sp.position_ned_m = Vector3p(north, east, down);
        return sp;
    }

    AP_ExternalControl::TrajectorySetpoint velocity(float north, float east, float down)
    {
        AP_ExternalControl::TrajectorySetpoint sp {};
        sp.use_velocity = true;
        sp.velocity_ned_ms = Vector3f(north, east, down);
        return sp;
    }

    AP_ExternalControl::AttitudeSetpoint attitude(float roll_deg, float pitch_deg)
    {
        AP_ExternalControl::AttitudeSetpoint sp {};
        sp.attitude.from_euler(radians(roll_deg), radians(pitch_deg), 0.0f);
        sp.use_thrust = true;
        sp.thrust = 0.5f;
        return sp;
    }

    AP_ExternalControl::AttitudeSetpoint rates(float roll_rads, float pitch_rads, float yaw_rads)
    {
        AP_ExternalControl::AttitudeSetpoint sp {};
        sp.use_body_rates = true;
        sp.body_rates_rads = Vector3f(roll_rads, pitch_rads, yaw_rads);
        sp.use_thrust = true;
        sp.thrust = 0.5f;
        return sp;
    }
};

TEST_F(FrontDoor, AcceptedSetpointsReachTheVehicleAndAreRecorded)
{
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(3, 4, 0), NAN), Result::ACCEPTED);
    EXPECT_EQ(vehicle.velocity_calls, 1);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::VELOCITY);
    EXPECT_EQ(vehicle.companion_trajectory(position(10, 0, -10)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::LOCAL_POSITION);
    EXPECT_EQ(vehicle.companion_trajectory(velocity(1, 0, 0)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::VELOCITY);
    EXPECT_EQ(vehicle.trajectory_calls, 2);
    EXPECT_EQ(vehicle.companion_attitude(attitude(10, 0)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::ATTITUDE);
    EXPECT_EQ(vehicle.companion_attitude(rates(0.5f, 0, 0)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::BODY_RATE);
    EXPECT_EQ(vehicle.attitude_calls, 2);
    EXPECT_EQ(vehicle.status().accepted_count, 5U);
    EXPECT_EQ(vehicle.status().rejected_count, 0U);
}

TEST_F(FrontDoor, StreamedVelocityIsWatched)
{
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(FrontDoor, VelocityAboveTheLimitIsInvalid)
{
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(15, 0, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(8, 8, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_trajectory(velocity(0, -15, 0)), Result::INVALID);
    EXPECT_EQ(vehicle.velocity_calls, 0);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.status().last_result, Result::INVALID);
    // at the limit, and at the limit with the rounding of a frame change
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(10, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(10.1f, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(10.3f, 0, 0), NAN), Result::INVALID);
}

TEST_F(FrontDoor, ClimbAboveTheLimitIsInvalid)
{
    // up is negative
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(0, 0, -3), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(0, 0, 2), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(0, 0, -2.5f), NAN), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(0, 0, 1.5f), NAN), Result::ACCEPTED);

    // the climb rate of an attitude setpoint
    AP_ExternalControl::AttitudeSetpoint sp = attitude(0, 0);
    sp.use_thrust = false;
    sp.climb_rate_ms = 20;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    sp.climb_rate_ms = -3;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    sp.climb_rate_ms = 2;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::ACCEPTED);
}

TEST_F(FrontDoor, AccelerationAboveTheLimitIsInvalid)
{
    AP_ExternalControl::TrajectorySetpoint sp {};
    sp.use_acceleration = true;
    sp.acceleration_ned_mss = Vector3f(5, 0, 0);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::INVALID);
    sp.acceleration_ned_mss = Vector3f(0, 0, -2);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::INVALID);
    sp.acceleration_ned_mss = Vector3f(2, 0, 0.5f);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::ACCEPTED);
}

TEST_F(FrontDoor, LeanAboveTheLimitIsInvalid)
{
    EXPECT_EQ(vehicle.companion_attitude(attitude(45, 0)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_attitude(attitude(0, -45)), Result::INVALID);
    // 25 degrees of roll and 25 degrees of pitch together are more than 30
    EXPECT_EQ(vehicle.companion_attitude(attitude(25, 25)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_attitude(attitude(180, 0)), Result::INVALID);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    EXPECT_EQ(vehicle.companion_attitude(attitude(20, 0)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_attitude(attitude(30, 0)), Result::ACCEPTED);
}

TEST_F(FrontDoor, RateAboveTheLimitIsInvalid)
{
    EXPECT_EQ(vehicle.companion_attitude(rates(10, 0, 0)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_attitude(rates(0, -10, 0)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_attitude(rates(0, 0, 2)), Result::INVALID);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    EXPECT_EQ(vehicle.companion_attitude(rates(3, 3, 1.5f)), Result::ACCEPTED);
}

TEST_F(FrontDoor, ThrustOutsideTheBandIsInvalid)
{
    AP_ExternalControl::AttitudeSetpoint sp = attitude(0, 0);
    sp.thrust = 0.02f;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    sp.thrust = 0.95f;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    sp.thrust = 1.5f;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    sp.thrust = 0.2f;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::ACCEPTED);
    sp.thrust = 0.8f;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::ACCEPTED);
}

TEST_F(FrontDoor, AttitudeWhileLandedIsNotReady)
{
    // a takeoff is possible only with the takeoff command
    vehicle.is_landed = true;
    AP_ExternalControl::AttitudeSetpoint sp = attitude(0, 0);
    sp.thrust = 0.7f;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_attitude(rates(0, 0, 0)), Result::NOT_READY);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    // it is a state and it is not bad data
    for (uint8_t i = 0; i < 20; i++) {
        EXPECT_EQ(vehicle.companion_attitude(sp), Result::NOT_READY);
    }
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(FrontDoor, QuaternionThatIsNotARotationIsInvalid)
{
    AP_ExternalControl::AttitudeSetpoint sp = attitude(0, 0);
    sp.attitude = Quaternion(0.1f, 0, 0, 0);
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    sp.attitude = Quaternion(NAN, 0, 0, 0);
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    sp.attitude = Quaternion(2, 0, 0, 0);
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);
    // a small error of the length is corrected
    sp.attitude = Quaternion(1.05f, 0, 0, 0);
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::ACCEPTED);
    EXPECT_NEAR(vehicle.last_attitude.attitude.length(), 1.0f, 1.0e-5f);
}

// The plan named this test PositionBelowTheFloorIsDenied. Owner ruling
// S-102 gives the result INVALID.
TEST_F(FrontDoor, PositionBelowTheFloorIsInvalid)
{
    // 1 m above home with a floor of 2 m
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -1)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_trajectory(position(5, 5, 3)), Result::INVALID);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -2.5f)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), Result::ACCEPTED);

    const Location low(0, 0, 100, Location::AltFrame::ABOVE_HOME);
    const Location high(0, 0, 1000, Location::AltFrame::ABOVE_HOME);
    EXPECT_EQ(vehicle.companion_global_position(low), Result::INVALID);
    EXPECT_EQ(vehicle.position_calls, 0);
    EXPECT_EQ(vehicle.companion_global_position(high), Result::ACCEPTED);
    // a height above the terrain is compared with the floor as it is
    const Location low_terrain(0, 0, 100, Location::AltFrame::ABOVE_TERRAIN);
    const Location high_terrain(0, 0, 1000, Location::AltFrame::ABOVE_TERRAIN);
    EXPECT_EQ(vehicle.companion_global_position(low_terrain), Result::INVALID);
    EXPECT_EQ(vehicle.companion_global_position(high_terrain), Result::ACCEPTED);

    // a velocity setpoint is not refused by the floor
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(0, 0, 1), NAN), Result::ACCEPTED);
}

TEST_F(FrontDoor, FloorCanBeSwitchedOffAndDoesNotApplyToARover)
{
    config.alt_min_m = -1.0f;
    reconfigure();
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -1)), Result::ACCEPTED);

    config.alt_min_m = 2.0f;
    reconfigure();
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -1)), Result::INVALID);
    vehicle.floor_applies = false;
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, 0)), Result::ACCEPTED);
}

TEST_F(FrontDoor, PositionOutsideTheFenceIsDenied)
{
    vehicle.fence_ok = false;
    EXPECT_EQ(vehicle.companion_trajectory(position(500, 0, -10)), Result::DENIED);
    const Location far_away(100000000, 0, 1000, Location::AltFrame::ABOVE_HOME);
    EXPECT_EQ(vehicle.companion_global_position(far_away), Result::DENIED);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.position_calls, 0);
    // a velocity setpoint has no target to test
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

// Vortex F-19 (EC-07): a target outside the fence is a refusal from the
// state of the vehicle. When the vehicle is not armed, or not in the
// guided mode or a segment, the result is NOT_READY, not DENIED. It is
// not bad data
TEST_F(FrontDoor, PositionOutsideTheFenceIsNotReadyWhenTheVehicleIsNotReady)
{
    vehicle.fence_ok = false;
    const Location far_away(100000000, 0, 1000, Location::AltFrame::ABOVE_HOME);

    // not armed
    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_trajectory(position(500, 0, -10)), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_global_position(far_away), Result::NOT_READY);
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);
    hal.util->set_soft_armed(true);

    // armed, in a mode that the companion selected but that is not the
    // guided mode: its own landing keeps the authority
    ASSERT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    ASSERT_EQ(vehicle.mode, MODE_LAND);
    ASSERT_EQ(vehicle.state(), State::ACTIVE);
    for (uint8_t i = 0; i < 12; i++) {
        EXPECT_EQ(vehicle.companion_trajectory(position(500, 0, -10)), Result::NOT_READY);
        EXPECT_EQ(vehicle.companion_global_position(far_away), Result::NOT_READY);
    }

    // nothing reached the vehicle, and the refusals are not bad data
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.position_calls, 0);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    // in the guided mode the same target is DENIED
    ASSERT_EQ(vehicle.companion_command(Command::GUIDED), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_trajectory(position(500, 0, -10)), Result::DENIED);
}

TEST_F(FrontDoor, ValuesThatAreNotFiniteAreInvalid)
{
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(NAN, 0, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(0, INFINITY, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), INFINITY), Result::INVALID);
    // EC-17: a group with a part that is not a number is refused
    AP_ExternalControl::TrajectorySetpoint sp = position(0, 0, -10);
    sp.position_ned_m.y = NAN;
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::INVALID);
    sp = position(0, 0, -10);
    sp.use_velocity = true;
    sp.velocity_ned_ms = Vector3f(1, NAN, 0);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::INVALID);
    // nothing commanded
    EXPECT_EQ(vehicle.companion_trajectory(AP_ExternalControl::TrajectorySetpoint {}), Result::INVALID);
    EXPECT_EQ(vehicle.companion_airspeed(NAN), Result::INVALID);
    EXPECT_EQ(vehicle.velocity_calls, 0);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.airspeed_calls, 0);
}

TEST_F(FrontDoor, ValuesThatAreNotCommandedReachTheVehicleAsZero)
{
    AP_ExternalControl::TrajectorySetpoint sp = velocity(1, 0, 0);
    sp.position_ned_m = Vector3p(NAN, NAN, NAN);
    sp.yaw_rad = NAN;
    sp.yaw_rate_rads = NAN;
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::ACCEPTED);
    EXPECT_TRUE(vehicle.last_trajectory.position_ned_m.is_zero());
    EXPECT_FLOAT_EQ(vehicle.last_trajectory.yaw_rad, 0.0f);
    EXPECT_FLOAT_EQ(vehicle.last_trajectory.yaw_rate_rads, 0.0f);
}

TEST_F(FrontDoor, YawIsWrapped)
{
    AP_ExternalControl::TrajectorySetpoint sp = position(0, 0, -10);
    sp.use_yaw = true;
    sp.yaw_rad = float(3.0 * M_PI);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::ACCEPTED);
    EXPECT_NEAR(fabsf(vehicle.last_trajectory.yaw_rad), float(M_PI), 1.0e-4f);
    sp.yaw_rad = 2000.0f;
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::INVALID);
}

TEST_F(FrontDoor, VehicleRefusalIsNotReadyOrDenied)
{
    vehicle.setpoint_works = false;
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::DENIED);
    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
}

TEST(HeadingFrame, HeadingFrameToNedUsesYawOnly)
{
    // forward at a heading of east is a velocity to the east
    Vector3f ned = AP_ExternalControl::heading_frame_to_ned(Vector3f(6, 0, 0), radians(90.0f));
    EXPECT_NEAR(ned.x, 0.0f, 1.0e-5f);
    EXPECT_NEAR(ned.y, 6.0f, 1.0e-5f);
    EXPECT_FLOAT_EQ(ned.z, 0.0f);
    // right at a heading of east is a velocity to the south
    ned = AP_ExternalControl::heading_frame_to_ned(Vector3f(0, 2, 0), radians(90.0f));
    EXPECT_NEAR(ned.x, -2.0f, 1.0e-5f);
    EXPECT_NEAR(ned.y, 0.0f, 1.0e-5f);
    // down stays down, for each heading
    ned = AP_ExternalControl::heading_frame_to_ned(Vector3f(3, 0, 1), radians(-135.0f));
    EXPECT_FLOAT_EQ(ned.z, 1.0f);
    EXPECT_NEAR(ned.xy().length(), 3.0f, 1.0e-5f);
}

TEST_F(FrontDoor, BodyVelocityIsTurnedByTheYawOfTheVehicle)
{
    // EC-08: the function has no roll or pitch angle as an input, so a
    // forward demand cannot give a vertical speed
    vehicle.yaw_rad = radians(90.0f);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(6, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_NEAR(vehicle.last_velocity.x, 0.0f, 1.0e-5f);
    EXPECT_NEAR(vehicle.last_velocity.y, 6.0f, 1.0e-5f);
    EXPECT_FLOAT_EQ(vehicle.last_velocity.z, 0.0f);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(15, 0, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(NAN, 0, 0), NAN), Result::INVALID);
}

TEST_F(FrontDoor, SetpointRefusedWhenLatchedOrCutOff)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1900;
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_attitude(attitude(0, 0)), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_global_position(Location(0, 0, 1000, Location::AltFrame::ABOVE_HOME)), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_airspeed(20), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_arm(true), Result::NO_AUTHORITY);
    // the watchdog does the release
    advance_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::RC_CUTOFF);

    // the switch goes off, and a failsafe sets the latch
    vehicle.rc_pwm[6] = 1100;
    advance_ms(50);
    grant();
    vehicle.set_mode(MODE_RTL, ModeReason::RADIO_FAILSAFE);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_attitude(attitude(0, 0)), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::GUIDED), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_arm(true), Result::NO_AUTHORITY);

    // nothing reached the vehicle
    EXPECT_EQ(vehicle.velocity_calls, 0);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    EXPECT_EQ(vehicle.position_calls, 0);
    EXPECT_EQ(vehicle.airspeed_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.end_segment_calls, 0);
    EXPECT_EQ(vehicle.arm_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
}

TEST_F(FrontDoor, OnlyTheCompanionModeIsAccepted)
{
    // EC-01, S-88
    for (uint16_t mode = 0; mode < 256; mode++) {
        if (mode == MODE_GUIDED) {
            continue;
        }
        ASSERT_EQ(vehicle.companion_set_mode(uint8_t(mode)), Result::DENIED) << "mode " << mode;
        // Vortex F-19 (S-113): DENIED is not bad data. The refusals need no pace
        advance_with_heartbeat_ms(10);
    }
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);

    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::ACCEPTED);
    EXPECT_EQ(vehicle.set_mode_calls, 1);
    EXPECT_EQ(vehicle.mode_reason, ModeReason::DDS_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

// Vortex F-19 (owner ruling S-113): inverted by design. Before S-113 ten refused
// modes in a short time set the bad-data latch
TEST_F(FrontDoor, RefusedModesInAShortTimeAreNotBadData)
{
    for (uint8_t i = 0; i < 30; i++) {
        EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
    }
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(FrontDoor, TakeoffNeedsArmedLandedGuided)
{
    // EC-02
    vehicle.is_landed = true;

    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 0), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, -5), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 2.0e6f), Result::INVALID);

    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    hal.util->set_soft_armed(true);

    // in flight
    vehicle.is_landed = false;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 5), Result::DENIED);
    vehicle.is_landed = true;

    // in a mode that is not the guided mode itself
    ASSERT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    ASSERT_EQ(vehicle.companion_command(Command::GUIDED), Result::ACCEPTED);

    // the point at the takeoff height is outside the fence
    vehicle.fence_ok = false;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::DENIED);
    vehicle.fence_ok = true;

    // the vehicle refuses
    vehicle.takeoff_works = false;
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::DENIED);
    EXPECT_EQ(vehicle.takeoff_calls, 1);
    vehicle.takeoff_works = true;

    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::ACCEPTED);
    EXPECT_EQ(vehicle.takeoff_calls, 2);
    // the climb is the companion's doing: a release stops it
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(FrontDoor, LandReturnAndHoldCommands)
{
    EXPECT_EQ(vehicle.companion_command(Command::RTL, 1.0f), Result::ACCEPTED);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::DDS_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    // decision C-4: the hold of the companion is the hold of the vehicle
    // in the guided mode. From its own return the companion gets the
    // guided mode again
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.hold_calls, 1);

    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    EXPECT_EQ(vehicle.land_calls, 1);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    vehicle.land_works = false;
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command(99)), Result::UNSUPPORTED);
}

TEST_F(FrontDoor, HoldDoesNotTakeTheVehicleFromAMissionOfThePilot)
{
    // the vehicle is in a mode that the companion did not select. The
    // station selects it before the arm (S-112)
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    start_in(MODE_AUTO, ModeReason::GCS_COMMAND);
    grant();
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// Vortex F-19 (implicit authority fault): the value checks and the limits
// of each setpoint type come before the authority step. An invalid first
// setpoint of an implicit client takes no authority, and without authority
// its INVALID is not bad data
class ImplicitFrontDoor : public FrontDoor
{
protected:
    void SetUp() override
    {
        FrontDoor::SetUp();
        // the companion gave the authority up: a stream can take it again
        vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
        config.implicit_authority = true;
        reconfigure();
        ASSERT_EQ(vehicle.state(), State::RELEASED);
    }

    // twelve refusals with no authority: INVALID, and no latch
    template <typename F>
    void expect_invalid_takes_no_authority(F setpoint)
    {
        for (uint8_t i = 0; i < 12; i++) {
            EXPECT_EQ(setpoint(), Result::INVALID);
        }
        EXPECT_EQ(vehicle.state(), State::RELEASED);
        EXPECT_EQ(vehicle.reason(), Reason::RELEASED_BY_COMPANION);
        EXPECT_EQ(vehicle.latch(), Latch::NONE);
        EXPECT_EQ(vehicle.status().last_result, Result::INVALID);
    }

    // a valid setpoint then takes the implicit authority, as before
    void expect_valid_takes_authority(Result result)
    {
        EXPECT_EQ(result, Result::ACCEPTED);
        EXPECT_EQ(vehicle.state(), State::ACTIVE);
    }
};

TEST_F(ImplicitFrontDoor, InvalidVelocityTakesNoAuthority)
{
    expect_invalid_takes_no_authority([this] { return vehicle.companion_velocity(Vector3f(NAN, 0, 0), NAN); });
    expect_invalid_takes_no_authority([this] { return vehicle.companion_velocity(Vector3f(20, 0, 0), NAN); });
    expect_invalid_takes_no_authority([this] { return vehicle.companion_velocity(Vector3f(1, 0, 0), INFINITY); });
    EXPECT_EQ(vehicle.velocity_calls, 0);
    expect_valid_takes_authority(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN));
}

TEST_F(ImplicitFrontDoor, InvalidBodyVelocityTakesNoAuthority)
{
    expect_invalid_takes_no_authority([this] { return vehicle.companion_body_velocity(Vector3f(0, NAN, 0), NAN); });
    // above the climb limit of the vehicle
    expect_invalid_takes_no_authority([this] { return vehicle.companion_body_velocity(Vector3f(0, 0, -5), NAN); });
    EXPECT_EQ(vehicle.velocity_calls, 0);
    expect_valid_takes_authority(vehicle.companion_body_velocity(Vector3f(1, 0, 0), NAN));
}

TEST_F(ImplicitFrontDoor, InvalidTrajectoryTakesNoAuthority)
{
    expect_invalid_takes_no_authority([this] { return vehicle.companion_trajectory(AP_ExternalControl::TrajectorySetpoint {}); });
    AP_ExternalControl::TrajectorySetpoint nan_position = position(0, 0, -10);
    nan_position.position_ned_m.y = NAN;
    expect_invalid_takes_no_authority([nan_position, this] { return vehicle.companion_trajectory(nan_position); });
    expect_invalid_takes_no_authority([this] { return vehicle.companion_trajectory(velocity(20, 0, 0)); });
    AP_ExternalControl::TrajectorySetpoint accel {};
    accel.use_acceleration = true;
    accel.acceleration_ned_mss = Vector3f(5, 0, 0);
    expect_invalid_takes_no_authority([accel, this] { return vehicle.companion_trajectory(accel); });
    // below the altitude floor
    expect_invalid_takes_no_authority([this] { return vehicle.companion_trajectory(position(0, 0, -1)); });
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    expect_valid_takes_authority(vehicle.companion_trajectory(position(0, 0, -10)));
}

TEST_F(ImplicitFrontDoor, InvalidGlobalPositionTakesNoAuthority)
{
    expect_invalid_takes_no_authority([this] { return vehicle.companion_global_position(Location()); });
    // below the altitude floor
    expect_invalid_takes_no_authority([this] { return vehicle.companion_global_position(Location(0, 0, 100, Location::AltFrame::ABOVE_HOME)); });
    EXPECT_EQ(vehicle.position_calls, 0);
    expect_valid_takes_authority(vehicle.companion_global_position(Location(0, 0, 1000, Location::AltFrame::ABOVE_HOME)));
}

TEST_F(ImplicitFrontDoor, InvalidAttitudeTakesNoAuthority)
{
    // a lean above the limit, a rate above the limit, a thrust outside the
    // band, a quaternion that is not a rotation
    expect_invalid_takes_no_authority([this] { return vehicle.companion_attitude(attitude(45, 0)); });
    expect_invalid_takes_no_authority([this] { return vehicle.companion_attitude(rates(radians(400.0f), 0, 0)); });
    AP_ExternalControl::AttitudeSetpoint thrust = attitude(0, 0);
    thrust.thrust = 0.95f;
    expect_invalid_takes_no_authority([thrust, this] { return vehicle.companion_attitude(thrust); });
    AP_ExternalControl::AttitudeSetpoint not_rotation = attitude(0, 0);
    not_rotation.attitude = Quaternion(2, 0, 0, 0);
    expect_invalid_takes_no_authority([not_rotation, this] { return vehicle.companion_attitude(not_rotation); });
    EXPECT_EQ(vehicle.attitude_calls, 0);
    expect_valid_takes_authority(vehicle.companion_attitude(attitude(0, 0)));
}

TEST_F(ImplicitFrontDoor, InvalidAirspeedTakesNoAuthority)
{
    expect_invalid_takes_no_authority([this] { return vehicle.companion_airspeed(NAN); });
    expect_invalid_takes_no_authority([this] { return vehicle.companion_airspeed(2000); });
    EXPECT_EQ(vehicle.airspeed_calls, 0);
    expect_valid_takes_authority(vehicle.companion_airspeed(20));
}

// with authority the same setpoints are bad data, as before
TEST_F(FrontDoor, InvalidSetpointsWithAuthorityAreBadData)
{
    for (uint8_t i = 0; i < 10; i++) {
        EXPECT_EQ(vehicle.companion_velocity(Vector3f(20, 0, 0), NAN), Result::INVALID);
        advance_with_heartbeat_ms(40);
    }
    EXPECT_EQ(vehicle.latch(), Latch::BAD_DATA);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::BAD_DATA);
}

// Vortex F-19 (script item fault): in a NAV_SCRIPT_TIME item of a mission
// a Lua script flies the vehicle. The companion has authority (the station
// selected AUTO before the arm), but each setpoint and each command gets
// NOT_READY, and a heartbeat loss gives no loss action
TEST_F(FrontDoor, ScriptItemOfAMissionIsNotTheControlOfTheCompanion)
{
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    start_in(MODE_AUTO, ModeReason::GCS_COMMAND);
    grant();
    vehicle.script_item = true;
    ASSERT_FALSE(vehicle.in_external_control_mode());

    AP_ExternalControl::TrajectorySetpoint sp = velocity(1, 0, 0);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_attitude(attitude(0, 0)), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_global_position(Location(0, 0, 1000, Location::AltFrame::ABOVE_HOME)), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_airspeed(20), Result::NOT_READY);
    for (const Command command : { Command::HOLD, Command::LAND, Command::RTL, Command::GUIDED, Command::TAKEOFF, Command::END_SEGMENT }) {
        EXPECT_EQ(vehicle.companion_command(command, 10), Result::NOT_READY) << "command " << unsigned(command);
    }
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::NOT_READY);

    // nothing reached the vehicle, and the refusals are not bad data
    EXPECT_EQ(vehicle.velocity_calls, 0);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    EXPECT_EQ(vehicle.position_calls, 0);
    EXPECT_EQ(vehicle.airspeed_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.end_segment_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    // the heartbeat stops: the authority and the latch as always, but the
    // script keeps the vehicle. No loss action
    config.loss_action = LossAction::RTL;
    reconfigure();
    advance_ms(6000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
}

// Vortex F-19 (script item fault, S-116): in a NAV_SCRIPT_TIME item while
// the vehicle is armed, also the commands with no front door function of
// their own get NOT_READY: home, fence and servo of DDS
// (companion_command_authority()), and the arm and disarm service. The
// refusals are not bad data. The release of the authority is accepted
TEST_F(FrontDoor, ScriptItemRefusesTheOtherCommandsAndTheArmService)
{
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    start_in(MODE_AUTO, ModeReason::GCS_COMMAND);
    grant();
    vehicle.script_item = true;
    vehicle.is_landed = true;

    // the authority step of the DDS commands home, fence and servo, and of
    // the DDS arm and disarm service
    for (uint8_t i = 0; i < 20; i++) {
        EXPECT_EQ(vehicle.companion_command_authority(), Result::NOT_READY);
        advance_with_heartbeat_ms(40);
    }
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);

    // the arm and the disarm of the front door, also on the ground
    EXPECT_EQ(vehicle.companion_arm(true), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_arm(false), Result::NOT_READY);

    // the request of a different thread that the main thread does
    bool result = true;
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);

    // nothing reached the vehicle, and the refusals are not bad data
    EXPECT_EQ(vehicle.arm_calls, 0);
    EXPECT_EQ(vehicle.disarm_calls, 0);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_FALSE(vehicle.companion_locked_out());
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    // the release of the authority is always accepted
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::RELEASED_BY_COMPANION);
}

// Vortex F-19 (script item fault, S-116): the rule applies only while the
// vehicle is armed. Disarmed, the script does not fly the vehicle
TEST_F(FrontDoor, ScriptItemRuleAppliesOnlyWhileArmed)
{
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    start_in(MODE_AUTO, ModeReason::GCS_COMMAND);
    grant();
    vehicle.script_item = true;
    vehicle.is_landed = true;

    // the disarm after a landing keeps the authority
    vehicle.last_disarm = AP_Arming::Method::LANDED;
    disarm();
    ASSERT_EQ(vehicle.state(), State::ACTIVE);

    EXPECT_EQ(vehicle.companion_command_authority(), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_arm(true), Result::ACCEPTED);
    EXPECT_EQ(vehicle.arm_calls, 1);

    // armed again: the script has the control
    hal.util->set_soft_armed(true);
    EXPECT_EQ(vehicle.companion_command_authority(), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_arm(false), Result::NOT_READY);
    EXPECT_EQ(vehicle.disarm_calls, 0);
}

// Vortex F-19, F-22 (owner ruling S-106): the early end of a companion
// segment of a mission
TEST_F(FrontDoor, EndSegmentNeedsAnActiveSegment)
{
    // no segment: a state, not bad data
    for (uint8_t i = 0; i < 20; i++) {
        EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NOT_READY);
    }
    EXPECT_EQ(vehicle.end_segment_calls, 20);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);

    // the companion has authority in the mission mode of the station while
    // its segment is active. The station selects the mission mode before
    // the arm (S-112)
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    start_in(MODE_AUTO, ModeReason::GCS_COMMAND);
    grant();
    vehicle.segment_active = true;
    const uint32_t accepted = vehicle.status().accepted_count;
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::ACCEPTED);
    // the command selects no mode, and it is not a setpoint
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.mode_reason, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.status().accepted_count, accepted);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(FrontDoor, EndSegmentNeedsAuthority)
{
    vehicle.segment_active = true;
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.end_segment_calls, 0);
}

// Vortex F-19 (target fault): a location with latitude, longitude and
// altitude all zero is not initialised. It is refused before each check
// that reads its altitude
TEST_F(FrontDoor, GlobalPositionThatIsAllZeroIsInvalid)
{
    EXPECT_EQ(vehicle.companion_global_position(Location()), Result::INVALID);
    EXPECT_EQ(vehicle.companion_global_position(Location(0, 0, 0, Location::AltFrame::ABOVE_HOME)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_global_position(Location(0, 0, 0, Location::AltFrame::ABOVE_TERRAIN)), Result::INVALID);
    EXPECT_EQ(vehicle.position_calls, 0);
    EXPECT_EQ(vehicle.status().last_result, Result::INVALID);
    // a location with one value that is not zero is a target
    EXPECT_EQ(vehicle.companion_global_position(Location(0, 0, 1000, Location::AltFrame::ABOVE_HOME)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.position_calls, 1);
}

// ---------------------------------------------------------------------------
// Vortex F-19: the heartbeat watchdog, the slow arm and the release
// ---------------------------------------------------------------------------

// watchdog fault: a request does not move the time of the heartbeat watchdog
TEST_F(Authority, RepeatedRequestsDoNotFeedTheHeartbeatWatchdog)
{
    grant();
    // a companion that sends no heartbeat, and a request each 3 s
    advance_ms(3000);
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    advance_ms(1900);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    grant();
    // 5 s after the grant the watchdog acts, 2 s after the last request
    advance_ms(200);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.latch(), Latch::HEARTBEAT_TIMEOUT);
    expect_latched();
}

TEST_F(Authority, RepeatedRequestsWithHeartbeatsOfTheNewSessionKeepAuthority)
{
    grant();
    for (uint8_t i = 0; i < 10; i++) {
        advance_with_heartbeat_ms(3000);
        // the companion puts the number of each new session in its heartbeats
        grant();
    }
    advance_with_heartbeat_ms(3000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

// watchdog fault: an arm that waits for the logger for longer than the
// heartbeat timeout
TEST_F(Authority, SlowArmDoesNotTripTheHeartbeatWatchdog)
{
    grant();
    advance_with_heartbeat_ms(1000);
    vehicle.arm_delay_ms = 6000;
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    now_us += 50 * 1000ULL;
    vehicle.time_us = now_us;
    vehicle.update();
    // the clock of the test continues from the end of the arm
    now_us = vehicle.time_us;
    EXPECT_EQ(vehicle.arm_calls, 1);
    bool result = false;
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_TRUE(result);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);

    // the companion continues: it keeps the authority
    vehicle.arm_delay_ms = 0;
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    // the watchdog still acts after the arm
    advance_ms(5100);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
}

TEST_F(Authority, SlowArmKeepsAHeartbeatThatCameInTheArm)
{
    grant();
    advance_with_heartbeat_ms(1000);
    vehicle.arm_delay_ms = 3000;
    // a different thread gives a heartbeat at the end of the arm
    vehicle.beat_session_inside_arm = session;
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    now_us += 50 * 1000ULL;
    vehicle.time_us = now_us;
    vehicle.update();
    now_us = vehicle.time_us;
    // that heartbeat is not moved into the future: the watchdog counts from it
    vehicle.arm_delay_ms = 0;
    vehicle.beat_session_inside_arm = 0;
    advance_ms(4900);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    advance_ms(200);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
}

// failsafe fault: the companion gives up control in the time before the
// watchdog sees a failsafe that selected the guided mode (a Plane fence
// action). The target of the failsafe stays
TEST_F(Authority, ReleaseByTheCompanionDoesNotHoldOverAFailsafe)
{
    grant();
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    vehicle.set_mode(MODE_GUIDED, ModeReason::FENCE_BREACHED);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.hold_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE);
}

TEST_F(Authority, ReleaseByTheCompanionStillHoldsWithNoFailsafe)
{
    grant();
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (owner ruling S-112): "pilot has control" and the handover
// ---------------------------------------------------------------------------

TEST_F(Authority, PilotModeChangeGivesPilotHasControl)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    EXPECT_FALSE(vehicle.status().request_waiting);
    const uint32_t old_session = session;
    const uint32_t rejected = vehicle.status().rejected_count;
    session = expect_pilot_has_control();
    // the waiting request has its own session number
    EXPECT_NE(session, old_session);
    EXPECT_GT(vehicle.status().rejected_count, rejected);
    EXPECT_EQ(vehicle.request_texts, 1);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
}

TEST_F(Authority, EachPersonReasonGivesPilotHasControl)
{
    const ModeReason reasons[] {
        ModeReason::RC_COMMAND, ModeReason::AUX_FUNCTION, ModeReason::GCS_COMMAND,
        ModeReason::THROTTLE_LAND_ESCAPE, ModeReason::TOY_MODE, ModeReason::FRSKY_COMMAND,
    };
    for (const ModeReason reason : reasons) {
        start_in(MODE_GUIDED, ModeReason::DDS_COMMAND);
        grant();
        vehicle.set_mode(MODE_LOITER, reason);
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.state(), State::RELEASED) << "reason " << unsigned(reason);
        EXPECT_TRUE(vehicle.status().pilot_has_control) << "reason " << unsigned(reason);
        Reason deny;
        uint32_t s;
        EXPECT_FALSE(vehicle.request_authority(deny, s)) << "reason " << unsigned(reason);
        EXPECT_EQ(deny, Reason::PILOT_HAS_CONTROL) << "reason " << unsigned(reason);
        disarm();
        EXPECT_FALSE(vehicle.status().pilot_has_control) << "reason " << unsigned(reason);
        arm();
    }
}

TEST_F(Authority, OtherModeReasonsAreNotPilotHasControl)
{
    // the companion itself, the autopilot and a failsafe
    const ModeReason reasons[] {
        ModeReason::DDS_COMMAND, ModeReason::MISSION_END, ModeReason::SCRIPTING, ModeReason::BATTERY_FAILSAFE,
    };
    for (const ModeReason reason : reasons) {
        start_in(MODE_GUIDED, ModeReason::DDS_COMMAND);
        vehicle.set_mode(MODE_LAND, reason);
        advance_with_heartbeat_ms(50);
        EXPECT_FALSE(vehicle.status().pilot_has_control) << "reason " << unsigned(reason);
        disarm();
        arm();
    }
}

TEST_F(Authority, FailsafeKeepsItsLatchAndIsNotPilotHasControl)
{
    grant();
    vehicle.set_mode(MODE_RTL, ModeReason::RADIO_FAILSAFE);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.reason(), Reason::FAILSAFE_MODE_CHANGE);
    EXPECT_FALSE(vehicle.status().pilot_has_control);
    // the latch refuses the request first, and it makes no waiting request
    expect_latched();
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.request_texts, 0);
}

TEST_F(Authority, PilotHasControlOnlyWhileArmed)
{
    // the mode switch on the ground, then a person arms
    start_in(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_FALSE(vehicle.status().pilot_has_control);
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, PilotModeSelectionRightAfterTheArmGivesPilotHasControl)
{
    disarm();
    // the pilot arms and selects a mode before the watchdog sees the arm
    hal.util->set_soft_armed(true);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(50);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    session = expect_pilot_has_control();
}

TEST_F(Authority, PilotHasControlEndsAtTheDisarm)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    vehicle.last_disarm = AP_Arming::Method::RUDDER;
    disarm();
    EXPECT_FALSE(vehicle.status().pilot_has_control);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_DISARM);
    // on the ground the companion gets the authority
    grant();
    EXPECT_EQ(vehicle.reason(), Reason::GRANTED);
    arm();
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

// Vortex F-19 (status fault): a disarm after a landing ends a waiting
// request with no change of the reason
TEST_F(Authority, LandedDisarmKeepsTheReasonOfAWaitingRequest)
{
    expect_landing_disarm_keeps_the_reason(AP_Arming::Method::LANDED);
}

TEST_F(Authority, DisarmDelayKeepsTheReasonOfAWaitingRequest)
{
    expect_landing_disarm_keeps_the_reason(AP_Arming::Method::DISARMDELAY);
}

TEST_F(Authority, AutoLandedDisarmKeepsTheReasonOfAWaitingRequest)
{
    expect_landing_disarm_keeps_the_reason(AP_Arming::Method::AUTOLANDED);
}

TEST_F(Authority, EachMovingCommandIsRefusedWhilePilotHasControl)
{
    vehicle.limits_set = true;
    vehicle.is_landed = false;
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();

    AP_ExternalControl::TrajectorySetpoint sp {};
    sp.use_velocity = true;
    sp.velocity_ned_ms = Vector3f(1, 0, 0);
    AP_ExternalControl::AttitudeSetpoint att {};
    att.attitude = Quaternion(1, 0, 0, 0);
    att.use_thrust = true;
    att.thrust = 0.5f;
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::NO_AUTHORITY);
    for (const Command command : { Command::HOLD, Command::LAND, Command::RTL, Command::GUIDED, Command::TAKEOFF, Command::END_SEGMENT }) {
        EXPECT_EQ(vehicle.companion_command(command, 10), Result::NO_AUTHORITY) << "command " << unsigned(command);
    }
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_attitude(att), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_global_position(Location(0, 0, 1000, Location::AltFrame::ABOVE_HOME)), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_airspeed(20), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_arm(false), Result::NO_AUTHORITY);

    // nothing reached the vehicle, and the refusals are not bad data
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.end_segment_calls, 0);
    EXPECT_EQ(vehicle.velocity_calls, 0);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    EXPECT_EQ(vehicle.position_calls, 0);
    EXPECT_EQ(vehicle.airspeed_calls, 0);
    EXPECT_EQ(vehicle.disarm_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    // the commands do not end the waiting request
    EXPECT_TRUE(vehicle.status().request_waiting);
}

TEST_F(Authority, StationGuidedGrantsTheWaitingRequestAtOnce)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    const uint32_t waiting_session = session;
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);

    // the pilot confirms on the station, and the station selects the guided mode
    const uint16_t changes = vehicle.status().change_count;
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    // one run of the watchdog
    vehicle.update();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED);
    EXPECT_GT(vehicle.status().change_count, changes);
    EXPECT_FALSE(vehicle.status().pilot_has_control);
    EXPECT_FALSE(vehicle.status().request_waiting);
    // the session of the waiting request continues: its heartbeats count
    EXPECT_EQ(vehicle.status().session, waiting_session);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    advance_with_heartbeat_ms(10000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    // the companion flies
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

TEST_F(Authority, CommandAfterTheStationSelectionIsGrantedBeforeTheWatchdogRuns)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    // a setpoint comes before the watchdog runs: the handover acts first
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED);
}

TEST_F(Authority, PilotSwitchGuidedGrantsTheWaitingRequest)
{
    for (const ModeReason reason : { ModeReason::RC_COMMAND, ModeReason::AUX_FUNCTION }) {
        start_in(MODE_GUIDED, ModeReason::DDS_COMMAND);
        grant();
        vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        advance_with_heartbeat_ms(50);
        session = expect_pilot_has_control();
        vehicle.set_mode(MODE_GUIDED, reason);
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.state(), State::ACTIVE) << "reason " << unsigned(reason);
        EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED) << "reason " << unsigned(reason);
        disarm();
        arm();
    }
}

TEST_F(Authority, GuidedSelectedAgainInTheSameModeGrantsTheWaitingRequest)
{
    // the pilot selects the guided mode: the pilot has control
    grant();
    vehicle.set_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    // Plane: a request for the mode that the vehicle is in does not change
    // the reason of the mode. Only the hook sees the request
    vehicle.note_mode_request(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED);
}

TEST_F(Authority, OnlyAGuidedSelectionAfterTheRequestGrants)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    // the station selects the guided mode before the companion asks
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    session = expect_pilot_has_control();
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);

    // a different mode, a reason that is not a handover, a guided request
    // that fails: no grant
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    vehicle.set_mode(MODE_GUIDED, ModeReason::THROTTLE_LAND_ESCAPE);
    advance_with_heartbeat_ms(50);
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    vehicle.note_mode_request(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_TRUE(vehicle.status().request_waiting);

    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED);
}

TEST_F(Authority, RepeatedRequestKeepsTheWaitingRequest)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    const uint32_t first = expect_pilot_has_control();
    const uint16_t changes = vehicle.status().change_count;
    // a companion that starts again asks again: the same waiting request
    advance_ms(1000);
    EXPECT_EQ(expect_pilot_has_control(), first);
    EXPECT_EQ(vehicle.status().change_count, changes);
    // a request with no heartbeat does not keep it valid
    advance_ms(3000);
    EXPECT_EQ(expect_pilot_has_control(), first);
    advance_ms(1100);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    // no latch: the companion did not fly the vehicle
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
}

TEST_F(Authority, HeartbeatKeepsTheWaitingRequestAndGrantsNothing)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    advance_with_heartbeat_ms(60000, 500);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_TRUE(vehicle.status().request_waiting);
    EXPECT_TRUE(vehicle.status().heartbeat_seen);
}

TEST_F(Authority, WaitingRequestExpiresAfter120Seconds)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    advance_with_heartbeat_ms(119900, 500);
    EXPECT_TRUE(vehicle.status().request_waiting);
    // a repeated request does not move the time limit
    EXPECT_EQ(expect_pilot_has_control(), session);
    advance_with_heartbeat_ms(200);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
    // the station selects the guided mode: no request waits, no grant
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    // the companion asks again: a new waiting request
    const uint32_t old_session = session;
    session = expect_pilot_has_control();
    EXPECT_NE(session, old_session);
}

TEST_F(Authority, ReleaseCancelsTheWaitingRequest)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.reason(), Reason::RELEASED_BY_COMPANION);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, LatchEndsTheWaitingRequest)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    vehicle.set_mode(MODE_RTL, ModeReason::BATTERY_FAILSAFE);
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.latch(), Latch::FAILSAFE);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
}

TEST_F(Authority, CutoffEndsTheWaitingRequest)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1100;
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.reason(), Reason::RC_CUTOFF);
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(50);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
}

TEST_F(Authority, ImplicitGrantIsRefusedWhilePilotHasControl)
{
    config.implicit_authority = true;
    reconfigure();
    ASSERT_EQ(vehicle.check_authority(false), Result::ACCEPTED);
    // the companion gives up the authority itself, then the pilot selects a mode
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(50);
    ASSERT_EQ(vehicle.reason(), Reason::RELEASED_BY_COMPANION);
    // before S-112 a stream took the authority here. Now it does not
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.request_texts, 0);
    // a deliberate command is a request: it waits
    EXPECT_EQ(vehicle.check_authority(true), Result::NO_AUTHORITY);
    EXPECT_TRUE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.request_texts, 1);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(50);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::HANDOVER_GRANTED);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (owner ruling S-112 with S-106): the mission of the pilot
// permits its companion segments
// ---------------------------------------------------------------------------

class PilotMission : public Authority
{
protected:
    // the companion flies, then the station selects AUTO in flight. The
    // mission has not reached its companion segment yet
    void SetUp() override
    {
        Authority::SetUp();
        grant();
        vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
        advance_with_heartbeat_ms(50);
        ASSERT_EQ(vehicle.state(), State::RELEASED);
        ASSERT_TRUE(vehicle.status().pilot_has_control);
    }

    // the mission reaches its companion segment
    void segment_starts()
    {
        vehicle.segment_active = true;
    }

    // the mission goes to its next item, and that item is again a
    // companion segment. The vehicle starts a new segment
    void next_item_is_a_segment()
    {
        vehicle.segment_id++;
    }
};

// Vortex F-19 (segment fault, S-116 "that item only"): the authority for a
// segment belongs to one segment item
TEST_F(PilotMission, AuthorityEndsWhenTheNextItemIsAgainASegment)
{
    segment_starts();
    advance_with_heartbeat_ms(50);
    grant();
    const uint32_t first_session = session;
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);

    next_item_is_a_segment();
    advance_with_heartbeat_ms(50);
    // as at a normal end of a segment: the pilot has control, no hold, no latch
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);

    // no grant in the second item without a new request
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);

    // a new request in the second item: a new grant, only for that item
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::GRANTED);
    EXPECT_NE(session, first_session);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    // the stream stops: stage 1 holds, and the authority stays
    advance_with_heartbeat_ms(1000);
    EXPECT_NE(vehicle.state(), State::RELEASED);
    const uint16_t holds = vehicle.hold_calls;

    // and it ends at the end of the second item, with no hold
    vehicle.segment_active = false;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
    EXPECT_EQ(vehicle.hold_calls, holds);
}

TEST_F(PilotMission, CommandAtTheItemChangeIsRefusedBeforeTheWatchdogRuns)
{
    segment_starts();
    advance_with_heartbeat_ms(50);
    grant();
    next_item_is_a_segment();
    // a setpoint and a command come before the watchdog runs
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
    EXPECT_EQ(vehicle.velocity_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    // a request at the same time gets a new grant for the second item
    const uint32_t first_session = session;
    grant();
    EXPECT_NE(session, first_session);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(PilotMission, WaitingRequestIsGrantedForOneSegmentItemOnly)
{
    session = expect_pilot_has_control();
    segment_starts();
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.state(), State::ACTIVE);
    ASSERT_FALSE(vehicle.status().request_waiting);

    next_item_is_a_segment();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
    // the companion must ask for each segment: no grant at the start of
    // the second item
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_FALSE(vehicle.status().request_waiting);
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(PilotMission, ImplicitAuthorityIsForOneSegmentItem)
{
    config.implicit_authority = true;
    reconfigure();
    segment_starts();
    ASSERT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    next_item_is_a_segment();
    // a stream does not take the authority in the second item
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
    // a deliberate command asks again: a new grant for the second item
    EXPECT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(PilotMission, OtherItemsOfTheMissionStayPilotHasControl)
{
    session = expect_pilot_has_control();
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
}

TEST_F(PilotMission, SegmentStartGrantsTheWaitingRequest)
{
    session = expect_pilot_has_control();
    const uint32_t waiting_session = session;
    segment_starts();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::GRANTED);
    // the state stays: the authority is only for the segment
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    EXPECT_FALSE(vehicle.status().request_waiting);
    EXPECT_EQ(vehicle.status().session, waiting_session);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(3000);
    EXPECT_NE(vehicle.state(), State::RELEASED);
}

TEST_F(PilotMission, RequestInTheSegmentIsGranted)
{
    segment_starts();
    advance_with_heartbeat_ms(50);
    // no request waited: no grant at the start of the segment
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    EXPECT_EQ(vehicle.request_texts, 0);
}

TEST_F(PilotMission, SegmentEndRemovesTheAuthority)
{
    segment_starts();
    advance_with_heartbeat_ms(50);
    grant();
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    // the time limit, the end command or the next item ends the segment
    vehicle.segment_active = false;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_HAS_CONTROL);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    // the mission continues: no hold, no latch
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    session = expect_pilot_has_control();
}

TEST_F(PilotMission, ModeChangeInTheSegmentRemovesTheAuthority)
{
    segment_starts();
    advance_with_heartbeat_ms(50);
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    session = expect_pilot_has_control();
}

TEST_F(PilotMission, CompanionDoesNotLeaveTheMissionOfThePilot)
{
    segment_starts();
    advance_with_heartbeat_ms(50);
    grant();
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::DENIED);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    // the companion can end its segment early (S-106)
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::ACCEPTED);
    EXPECT_EQ(vehicle.latch(), Latch::NONE);
}

TEST_F(PilotMission, ImplicitAuthorityInTheSegment)
{
    config.implicit_authority = true;
    reconfigure();
    segment_starts();
    // a stream after the takeover of the station takes no authority
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NO_AUTHORITY);
    // a deliberate command takes it in the segment
    EXPECT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    EXPECT_TRUE(vehicle.status().pilot_has_control);
    vehicle.segment_active = false;
    advance_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
}

TEST_F(Authority, SegmentOfAMissionSelectedBeforeTheArmIsAsBefore)
{
    // the station selects AUTO on the ground: no "pilot has control"
    start_in(MODE_AUTO, ModeReason::GCS_COMMAND);
    vehicle.segment_active = true;
    grant();
    EXPECT_FALSE(vehicle.status().pilot_has_control);
    vehicle.segment_active = false;
    advance_with_heartbeat_ms(200);
    // the authority stays, as before S-112
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, RequestTextAtMostEachTenSeconds)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    session = expect_pilot_has_control();
    EXPECT_EQ(vehicle.request_texts, 1);
    for (uint8_t i = 0; i < 9; i++) {
        advance_with_heartbeat_ms(1000);
        EXPECT_EQ(expect_pilot_has_control(), session);
    }
    EXPECT_EQ(vehicle.request_texts, 1);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(expect_pilot_has_control(), session);
    EXPECT_EQ(vehicle.request_texts, 2);
}

#endif // AP_EXTERNAL_CONTROL_ENABLED

AP_GTEST_MAIN()
