/*
  Tests for the companion control of AP_ExternalControl.

  Vortex F-19 (owner rulings S-122 to S-126): the flight mode is the
  authority. The companion is in control while the vehicle is armed, in
  GUIDED or in a companion segment of a mission, the RC cut-off is off and
  the companion was not lost. A fake vehicle stands in for Copter, Plane
  and Rover. The tests use it to drive each path without a simulator: when
  the companion is in control, what ends its control and why, what the
  watchdog does, and the checks of each setpoint and command.
 */
#include <AP_gtest.h>
#include <fenv.h>

#include <string.h>

#include <atomic>
#include <chrono>
#include <string>
#include <thread>

#include <AP_ExternalControl/AP_ExternalControl.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// the code under test sends texts to the ground station
GCS_Dummy _gcs;

#if AP_EXTERNAL_CONTROL_ENABLED

using Reason = AP_ExternalControl::ControlReason;
using Result = AP_ExternalControl::Result;
using Setpoint = AP_ExternalControl::SetpointType;
using LossAction = AP_ExternalControl::LossAction;
using Command = AP_ExternalControl::Command;
using Status = AP_ExternalControl::Status;
using Owner = AP_ExternalControl::TargetOwner;

// the mode numbers of Copter
static constexpr uint8_t MODE_STABILIZE = 0;
static constexpr uint8_t MODE_AUTO = 3;
static constexpr uint8_t MODE_GUIDED = 4;
static constexpr uint8_t MODE_LOITER = 5;
static constexpr uint8_t MODE_RTL = 6;
static constexpr uint8_t MODE_LAND = 9;

class FakeVehicle : public AP_ExternalControl
{
public:
    // the state of the vehicle. The test sets it
    uint8_t mode = MODE_GUIDED;
    ModeReason mode_reason = ModeReason::GCS_COMMAND;
    uint16_t rc_pwm[16] {};
    bool rc_valid = true;
    bool have_vehicle = true;
    bool limits_set = false;            // false: the vehicle gives no limits
    bool floor_applies = true;
    bool is_landed = true;
    // a circle fence of 300 m that acts. The companion has control with it
    AP_ExternalControl_FenceRule::Fence fence { true, true, 300.0f, false, false, 0 };
    bool fence_ok = true;
    float fence_alt_max_m = 100000.0f;  // the fence ceiling, m above home
    bool takeoff_above_ground = false;  // the takeoff height is above the ground (a rangefinder)
    float ground_m = 0.0f;              // the ground, m above home
    bool takeoff_target_known = true;
    bool segment_active = false;        // a NAV_GUIDED_ENABLE item of the mission in AUTO
    bool next_item_lifts = true;        // the mission can lift the vehicle after the segment
    uint32_t segment_id = 1;            // changes at each start of a segment item
    bool script_item = false;           // a NAV_SCRIPT_TIME item of the mission in AUTO
    bool failsafe = false;              // a failsafe of the vehicle is active
    bool landing_sequence = false;      // the mission is in its landing sequence
    bool rtl_uses_mission = false;      // RTL continues with the mission (RTL_AUTOLAND of Plane)
    float yaw_rad = 0.0f;
    bool sticks = false;                // the pilot moves the vehicle with a stick
    AP_ExternalControl_LossWait::Battery battery = AP_ExternalControl_LossWait::Battery::GOOD;

    // what the vehicle can do
    uint32_t arm_changes = 0;
    bool hold_and_refuse = false;       // a refused target stops the vehicle (Copter with no terrain data)
    bool hold_works = true;
    bool land_works = true;
    bool rtl_works = true;
    bool setpoint_works = true;
    bool mode_change_works = true;
    bool takeoff_works = true;
    bool disarm_works = true;

    // models of a different thread and of a slow disarm
    bool abandon_inside_disarm = false;     // the thread gives up while the main thread disarms
    uint32_t disarm_delay_ms = 0;           // the disarm waits, for example for the logger
    uint32_t beat_inside_disarm = 0;        // a heartbeat with this counter comes at the end of the disarm

    // what the vehicle was told to do
    uint16_t hold_calls = 0;
    uint16_t land_calls = 0;
    uint16_t rtl_calls = 0;
    uint16_t arm_calls = 0;
    uint16_t disarm_calls = 0;
    uint16_t velocity_calls = 0;
    uint16_t trajectory_calls = 0;
    uint16_t attitude_calls = 0;
    uint16_t position_calls = 0;
    uint16_t airspeed_calls = 0;
    uint16_t takeoff_calls = 0;
    uint16_t set_mode_calls = 0;
    uint16_t end_segment_calls = 0;
    uint16_t request_texts = 0;         // the texts "Companion requests control" (S-126)
    uint16_t fence_texts = 0;           // the texts "Companion: switch the fence on"
    uint16_t skip_texts = 0;            // the texts "Guided segment: fence off, skipped"
    uint16_t silent_texts = 0;          // the texts "ExtCtrl: no heartbeat from the companion"
    uint16_t back_texts = 0;            // the texts "ExtCtrl: companion heartbeat is back"
    uint32_t segment_limit_ms = 0;      // the time limit of the segment, 0 for none

    // Vortex S-150: the lease parameter DDS_UPD_LOCK
    bool lock_present = true;           // false: a build with no DDS
    int16_t lock_value = 0;             // the value in RAM
    int16_t lock_saved = 0;             // the value in storage
    uint16_t lock_saves = 0;            // the saves of the vehicle
    uint16_t lock_expired_texts = 0;    // "Update lock expired"
    uint16_t lock_cleared_texts = 0;    // "Update lock cleared"
    uint16_t lock_refused_texts = 0;    // "Update lock refused: armed"
    bool watchdog_in_flight = false;    // this boot is a watchdog reset of an armed vehicle
    // the boot gives the lease parameter to the vehicle
    void boot()
    {
        update_lock_boot();
    }
    ModeReason last_action_reason = ModeReason::UNKNOWN;
    bool last_rtl_smart = false;
    AP_Arming::Method last_disarm_method = AP_Arming::Method::UNKNOWN;
    bool last_disarm_checks = false;
    Vector3f last_velocity;
    TrajectorySetpoint last_trajectory {};
    AttitudeSetpoint last_attitude {};

    // the test drives time itself: on most boards the HAL clock cannot be
    // stopped and stepped (on Linux only in Replay builds)
    uint64_t time_us = 0;

    // as on each vehicle, a new target tells the companion control
    bool hold() override
    {
        hold_calls++;
        if (hold_works) {
            note_guided_target();
        }
        return hold_works;
    }
    // the companion never arms (S-125): this must never be called
    bool arm(AP_Arming::Method method, bool do_arming_checks) override
    {
        arm_calls++;
        return true;
    }
    bool disarm(AP_Arming::Method method, bool do_disarm_checks) override
    {
        disarm_calls++;
        last_disarm_method = method;
        last_disarm_checks = do_disarm_checks;
        time_us += uint64_t(disarm_delay_ms) * 1000ULL;
        if (beat_inside_disarm != 0) {
            heartbeat(beat_inside_disarm);
        }
        if (abandon_inside_disarm) {
            abandon_inside_disarm = false;
            abandon_arm_request();
            EXPECT_TRUE(queue_arm_request(true));
        }
        if (disarm_works) {
            hal.util->set_soft_armed(false);
        }
        return disarm_works;
    }
    bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads) override
    {
        velocity_calls++;
        last_velocity = linear_velocity_ned_ms;
        return setpoint_result();
    }
    bool set_trajectory(const TrajectorySetpoint &sp) override
    {
        trajectory_calls++;
        last_trajectory = sp;
        return setpoint_result();
    }
    bool set_attitude(const AttitudeSetpoint &sp) override
    {
        attitude_calls++;
        last_attitude = sp;
        return setpoint_result();
    }
    bool set_global_position(const Location &loc) override
    {
        position_calls++;
        return setpoint_result();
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
    // a setpoint that the vehicle accepts is a new target
    bool setpoint_result()
    {
        if (setpoint_works || hold_and_refuse) {
            note_guided_target();
        }
        return setpoint_works;
    }
    // a real vehicle changes its flight mode when it lands or returns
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
        last_rtl_smart = smart;
        last_action_reason = reason;
        if (rtl_works) {
            set_mode(MODE_RTL, reason);
        }
        return rtl_works;
    }
    // GUIDED, and a companion segment of a mission in AUTO. As on each
    // vehicle, this is false in a NAV_SCRIPT_TIME item (the tests never
    // set script_item and segment_active together)
    bool in_external_control_mode() const override
    {
        return mode == MODE_GUIDED || in_companion_segment();
    }

    // a mode change of the pilot, the station, a failsafe or the autopilot
    // As on each vehicle, an entry into a mode tells the companion control
    void set_mode(uint8_t new_mode, ModeReason reason)
    {
        const bool entry = new_mode != mode;
        mode = new_mode;
        mode_reason = reason;
        if (entry) {
            note_mode_entry();
        } else {
            note_same_mode(reason);
        }
    }

    // MAV_CMD_DO_REPOSITION of Plane: it always selects GUIDED, and then it
    // sets the target. Copter and Rover select GUIDED only from a different
    // mode
    void reposition()
    {
        set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        note_guided_target();
    }

    // a disarm and an arm between two runs of the watchdog
    void disarm_and_arm()
    {
        arm_changes++;
    }

    Status status() const
    {
        Status s {};
        get_status(s);
        return s;
    }

protected:
    uint16_t rc_input_pwm(uint8_t channel) const override
    {
        return (channel >= 1 && channel <= 16) ? rc_pwm[channel - 1] : 0;
    }
    bool rc_input_valid() const override
    {
        return rc_valid;
    }
    bool get_vehicle_mode(uint8_t &_mode, ModeReason &_reason) const override
    {
        _mode = mode;
        _reason = mode_reason;
        return have_vehicle;
    }
    uint32_t now_ms() const override
    {
        return uint32_t(time_us / 1000ULL);
    }
    uint32_t armed_change_ms() const override
    {
        return arm_changes;
    }
    bool get_limits(Limits &limits) const override
    {
        limits.altitude_floor = floor_applies;
        if (!limits_set) {
            return true;
        }
        // the values of a Copter with the default parameters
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
    bool segment_end_can_lift() const override
    {
        return next_item_lifts;
    }
    bool pilot_moves_vehicle() const override
    {
        return sticks;
    }
    AP_ExternalControl_LossWait::Battery loss_wait_battery() const override
    {
        return battery;
    }
    bool failsafe_active() const override
    {
        return failsafe;
    }
    bool flies_mission(bool &_landing_sequence) const override
    {
        if (mode == MODE_AUTO) {
            _landing_sequence = landing_sequence;
            return true;
        }
        _landing_sequence = rtl_uses_mission && mode == MODE_RTL;
        return _landing_sequence;
    }
    // the safety modes of the fake: a land, a return and a hold
    bool companion_safety_mode(uint8_t _mode) const override
    {
        return _mode == MODE_LAND || _mode == MODE_RTL || _mode == MODE_LOITER;
    }
    bool companion_hold_mode(uint8_t _mode) const override
    {
        return _mode == MODE_LOITER;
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
        if (takeoff_works) {
            note_guided_target();
        }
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
    // home and the EKF origin have the same position and height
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
        return fence_ok && loc.alt * 0.01f <= fence_alt_max_m;
    }
    bool takeoff_target(float alt_m, Location &loc) const override
    {
        if (!takeoff_target_known) {
            return false;
        }
        return AP_ExternalControl::takeoff_target(takeoff_above_ground ? ground_m + alt_m : alt_m, loc);
    }
    void get_fence(AP_ExternalControl_FenceRule::Fence &_fence) const override
    {
        _fence = fence;
    }
    void send_fence_text() override
    {
        fence_texts++;
    }
    void send_segment_skip_text() override
    {
        skip_texts++;
    }
    uint32_t segment_time_limit_ms() const override
    {
        return segment_limit_ms;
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
    bool in_script_control() const override
    {
        return mode == MODE_AUTO && script_item;
    }
    bool update_lock_get(int16_t &value_s) const override
    {
        if (!lock_present) {
            return false;
        }
        value_s = lock_value;
        return true;
    }
    void update_lock_set(int16_t value_s, bool save) override
    {
        lock_value = value_s;
        if (save) {
            lock_saved = value_s;
            lock_saves++;
        }
    }
    bool restart_in_flight() const override
    {
        return watchdog_in_flight;
    }
    void send_silence_text(bool back) override
    {
        if (back) {
            back_texts++;
        } else {
            silent_texts++;
        }
    }
    void send_update_lock_text(UpdateLockText text) override
    {
        switch (text) {
        case UpdateLockText::EXPIRED:
            lock_expired_texts++;
            break;
        case UpdateLockText::CLEARED:
            lock_cleared_texts++;
            break;
        case UpdateLockText::REFUSED_ARMED:
            lock_refused_texts++;
            break;
        }
    }
};

class CompanionControl : public ::testing::Test
{
protected:
    FakeVehicle vehicle;
    uint64_t now_us = 10 * 1000 * 1000ULL;

    AP_ExternalControl::Config config {
        .setpoint_timeout_ms = 500,
        .heartbeat_timeout_ms = 5000,
        .loss_action = LossAction::HOLD,
        .loss_wait_s = 0,
        .rc_cutoff_channel = 0,
        .companion_enabled = true,
        .companion_running = true,
        .no_rc_by_design = false,
        .alt_min_m = 2.0f,
    };

    // the counter of the companion heartbeat
    uint32_t heartbeat_counter = 0;

    // the vehicle is armed in GUIDED: the companion is in control from
    // the first run of the watchdog
    void SetUp() override
    {
        vehicle.time_us = now_us;
        hal.util->set_soft_armed(true);
        vehicle.set_config(config);
        vehicle.update();
    }

    void TearDown() override
    {
        hal.util->set_soft_armed(false);
    }

    // move time forward and run the watchdog as the scheduler does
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

    // move time forward while the companion sends its heartbeat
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

    // one heartbeat with a new counter
    void beat()
    {
        vehicle.heartbeat(++heartbeat_counter);
    }

    // the companion sends one more heartbeat and stops. The watchdog acts
    // 5050 ms after it
    void lose_heartbeat()
    {
        beat();
        advance_ms(5100);
    }

    // the pilot, the station, a failsafe or the autopilot selects a mode.
    // Then the watchdog runs one time
    void select_mode(uint8_t mode, ModeReason why)
    {
        vehicle.set_mode(mode, why);
        advance_with_heartbeat_ms(50);
    }

    void reconfigure()
    {
        vehicle.set_config(config);
    }

    // the RC cut-off switch is on channel 7
    void use_cutoff_channel()
    {
        config.rc_cutoff_channel = 7;
        reconfigure();
    }

    // the pilot sets the cut-off switch to off. The cut-off ends after
    // 0.5 s of low values
    void switch_cutoff_off()
    {
        vehicle.rc_pwm[6] = 1100;
        advance_with_heartbeat_ms(600);
    }

    Reason reason() const
    {
        return vehicle.status().reason;
    }

    uint16_t changes() const
    {
        return vehicle.status().change_count;
    }

    static AP_ExternalControl::TrajectorySetpoint position(float north, float east, float down)
    {
        AP_ExternalControl::TrajectorySetpoint sp {};
        sp.use_position = true;
        sp.position_ned_m = Vector3p(north, east, down);
        return sp;
    }

    static AP_ExternalControl::TrajectorySetpoint velocity(float north, float east, float down)
    {
        AP_ExternalControl::TrajectorySetpoint sp {};
        sp.use_velocity = true;
        sp.velocity_ned_ms = Vector3f(north, east, down);
        return sp;
    }

    static AP_ExternalControl::AttitudeSetpoint attitude(float roll_deg, float pitch_deg)
    {
        AP_ExternalControl::AttitudeSetpoint sp {};
        sp.attitude.from_euler(radians(roll_deg), radians(pitch_deg), 0.0f);
        sp.use_thrust = true;
        sp.thrust = 0.5f;
        return sp;
    }

    static AP_ExternalControl::AttitudeSetpoint rates(float roll_rads, float pitch_rads, float yaw_rads)
    {
        AP_ExternalControl::AttitudeSetpoint sp {};
        sp.use_body_rates = true;
        sp.body_rates_rads = Vector3f(roll_rads, pitch_rads, yaw_rads);
        sp.use_thrust = true;
        sp.thrust = 0.5f;
        return sp;
    }

    // each setpoint type, with a valid value, gives this result
    void expect_each_setpoint(Result expected)
    {
        EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), expected);
        EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(1, 0, 0), NAN), expected);
        EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), expected);
        EXPECT_EQ(vehicle.companion_attitude(attitude(0, 0)), expected);
        EXPECT_EQ(vehicle.companion_global_position(Location(0, 0, 1000, Location::AltFrame::ABOVE_HOME)), expected);
        EXPECT_EQ(vehicle.companion_airspeed(20), expected);
    }

    // no setpoint function of the vehicle was called
    void expect_no_setpoint_reached_the_vehicle()
    {
        EXPECT_EQ(vehicle.velocity_calls, 0);
        EXPECT_EQ(vehicle.trajectory_calls, 0);
        EXPECT_EQ(vehicle.attitude_calls, 0);
        EXPECT_EQ(vehicle.position_calls, 0);
        EXPECT_EQ(vehicle.airspeed_calls, 0);
    }
};

// ---------------------------------------------------------------------------
// S-122: in control only when armed, in GUIDED or a segment, and not cut off
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, InControlWhenArmedInGuided)
{
    EXPECT_TRUE(vehicle.in_control());
    const Status s = vehicle.status();
    EXPECT_TRUE(s.in_control);
    EXPECT_FALSE(s.rc_cutoff);
    EXPECT_FALSE(s.segment);
    EXPECT_EQ(s.mode, MODE_GUIDED);
    EXPECT_EQ(s.reason, Reason::NONE);

    expect_each_setpoint(Result::ACCEPTED);
    // the velocity and the velocity in the heading frame
    EXPECT_EQ(vehicle.velocity_calls, 2);
    EXPECT_EQ(vehicle.trajectory_calls, 1);
    EXPECT_EQ(vehicle.attitude_calls, 1);
    EXPECT_EQ(vehicle.position_calls, 1);
    EXPECT_EQ(vehicle.airspeed_calls, 1);
    EXPECT_EQ(vehicle.status().accepted_count, 6U);
    EXPECT_EQ(vehicle.status().rejected_count, 0U);
}

TEST_F(CompanionControl, NotInControlWhenDisarmed)
{
    hal.util->set_soft_armed(false);
    // the setpoint sees the disarm before the watchdog runs
    expect_each_setpoint(Result::NOT_READY);
    expect_no_setpoint_reached_the_vehicle();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::DISARMED);
    EXPECT_EQ(vehicle.status().rejected_count, 6U);
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);

    // armed again in GUIDED: in control again
    hal.util->set_soft_armed(true);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(CompanionControl, NotInControlOutsideGuidedOrASegment)
{
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    expect_each_setpoint(Result::NOT_READY);
    EXPECT_FALSE(vehicle.in_control());

    // AUTO with no companion segment
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    expect_each_setpoint(Result::NOT_READY);
    EXPECT_FALSE(vehicle.in_control());
    expect_no_setpoint_reached_the_vehicle();

    // the station selects GUIDED: in control again
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    expect_each_setpoint(Result::ACCEPTED);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(CompanionControl, NotInControlWhileCutOff)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    expect_each_setpoint(Result::CUT_OFF);
    expect_no_setpoint_reached_the_vehicle();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::CUT_OFF);
    EXPECT_TRUE(vehicle.status().rc_cutoff);
    EXPECT_EQ(vehicle.status().last_result, Result::CUT_OFF);
    // nothing was commanded: no hold
    EXPECT_EQ(vehicle.hold_calls, 0);

    // the switch goes off: in control again after 0.5 s
    vehicle.rc_pwm[6] = 1100;
    expect_each_setpoint(Result::CUT_OFF);
    expect_no_setpoint_reached_the_vehicle();
    advance_with_heartbeat_ms(500);
    expect_each_setpoint(Result::ACCEPTED);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(CompanionControl, NoVehicleMeansNoControl)
{
    vehicle.have_vehicle = false;
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_ms(10000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
}

// ---------------------------------------------------------------------------
// S-122: the reason of an end of control
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, PilotModeChangeEndsControl)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    // the pilot has the vehicle: no hold
    EXPECT_EQ(vehicle.hold_calls, 0);
    // the stream is forgotten: no setpoint timeout
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
}

TEST_F(CompanionControl, ModeChangeIsSeenByTheNextCommand)
{
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    // the watchdog did not run yet
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
}

TEST_F(CompanionControl, EachPersonReasonIsAPilotModeChange)
{
    const ModeReason reasons[] {
        ModeReason::RC_COMMAND, ModeReason::AUX_FUNCTION, ModeReason::THROTTLE_LAND_ESCAPE,
        ModeReason::TOY_MODE, ModeReason::FRSKY_COMMAND, ModeReason::GCS_COMMAND,
    };
    for (const ModeReason why : reasons) {
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        ASSERT_TRUE(vehicle.in_control()) << "reason " << unsigned(why);
        select_mode(MODE_LOITER, why);
        EXPECT_FALSE(vehicle.in_control()) << "reason " << unsigned(why);
        EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE) << "reason " << unsigned(why);
    }
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(CompanionControl, FailsafeEndsControl)
{
    const ModeReason failsafes[] {
        ModeReason::RADIO_FAILSAFE, ModeReason::BATTERY_FAILSAFE, ModeReason::GCS_FAILSAFE,
        ModeReason::EKF_FAILSAFE, ModeReason::GPS_GLITCH, ModeReason::FENCE_BREACHED,
        ModeReason::TERRAIN_FAILSAFE, ModeReason::AVOIDANCE, ModeReason::TERMINATE,
        ModeReason::CRASH_FAILSAFE, ModeReason::VTOL_FAILED_TRANSITION, ModeReason::VTOL_FAILED_TAKEOFF,
        ModeReason::FAILSAFE, ModeReason::DEADRECKON_FAILSAFE, ModeReason::MODE_TAKEOFF_FAILSAFE,
    };
    for (const ModeReason failsafe : failsafes) {
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        ASSERT_TRUE(vehicle.in_control()) << "failsafe " << unsigned(failsafe);
        select_mode(MODE_RTL, failsafe);
        EXPECT_FALSE(vehicle.in_control()) << "failsafe " << unsigned(failsafe);
        EXPECT_EQ(reason(), Reason::FAILSAFE) << "failsafe " << unsigned(failsafe);
    }
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(CompanionControl, AutopilotModeChangeIsOtherModeChange)
{
    const ModeReason reasons[] {
        ModeReason::MISSION_END, ModeReason::SCRIPTING, ModeReason::UNKNOWN,
        ModeReason::BRAKE_TIMEOUT, ModeReason::MISSION_CMD,
    };
    for (const ModeReason why : reasons) {
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        ASSERT_TRUE(vehicle.in_control()) << "reason " << unsigned(why);
        select_mode(MODE_LAND, why);
        EXPECT_FALSE(vehicle.in_control()) << "reason " << unsigned(why);
        EXPECT_EQ(reason(), Reason::OTHER_MODE_CHANGE) << "reason " << unsigned(why);
    }
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(CompanionControl, DisarmEndsControl)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    hal.util->set_soft_armed(false);
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::DISARMED);
    // a vehicle on the ground gets no hold
    EXPECT_EQ(vehicle.hold_calls, 0);

    // armed again in GUIDED: in control again
    hal.util->set_soft_armed(true);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(CompanionControl, CompanionModeChangeEndsControlWithItsOwnReason)
{
    // the land command of the companion
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::DDS_COMMAND);
    // the command itself records the end, before the watchdog runs
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::COMPANION_MODE_CHANGE);

    // a return
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::COMPANION_MODE_CHANGE);

    // a safety mode from the mode service
    select_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    ASSERT_EQ(reason(), Reason::COMPANION_MODE_CHANGE);
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    ASSERT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    select_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
    EXPECT_EQ(vehicle.mode_reason, ModeReason::DDS_COMMAND);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::COMPANION_MODE_CHANGE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(CompanionControl, StationOrPilotSelectsGuidedAgain)
{
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    ASSERT_FALSE(vehicle.in_control());

    // the station selects GUIDED. The next setpoint sees it before the
    // watchdog runs
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_TRUE(vehicle.in_control());

    // the pilot takes the vehicle, then gives it back with the mode switch
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    ASSERT_FALSE(vehicle.in_control());
    select_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

// ---------------------------------------------------------------------------
// owner ruling 2026-12-23: the mode rule of the companion
// ---------------------------------------------------------------------------

// each combination of the seven inputs. With the cut-off on, or for the
// present mode, the answer is always no. This table gives the answer for
// the others. The index bits from the left: armed, in control, own safety
// mode, safety mode, GUIDED
TEST(ModeRule, CompleteTable)
{
    const char *const permitted[8] {
        // disarmed: a safety mode or GUIDED. The control has no effect
        "0111", "0111", "0111", "0111",
        // armed: nothing, own safety mode, in control, the two
        "0000", "0011", "0011", "0011",
    };
    uint8_t count = 0;
    for (uint8_t bits = 0; bits < 128; bits++) {
        AP_ExternalControl::ModeRule rule {};
        rule.cut_off = (bits & 64) != 0;
        rule.same_mode = (bits & 32) != 0;
        rule.armed = (bits & 16) != 0;
        rule.in_control = (bits & 8) != 0;
        rule.own_safety_mode = (bits & 4) != 0;
        rule.safety_mode = (bits & 2) != 0;
        rule.guided = (bits & 1) != 0;
        const bool expected = !rule.cut_off && !rule.same_mode && permitted[(bits & 31) >> 2][bits & 3] == '1';
        EXPECT_EQ(AP_ExternalControl::companion_mode_rule(rule), expected) << "inputs " << unsigned(bits);
        count += expected ? 1 : 0;
    }
    EXPECT_EQ(count, 18);
}

TEST_F(CompanionControl, CompanionSelectsOnlyASafetyModeInFlight)
{
    // GUIDED and AUTO are not safety modes: only the station or the pilot
    // selects them in flight
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_AUTO), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_STABILIZE), Result::DENIED);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.status().last_result, Result::DENIED);

    for (const uint8_t safety_mode : { MODE_LOITER, MODE_RTL, MODE_LAND }) {
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        ASSERT_TRUE(vehicle.in_control());
        EXPECT_TRUE(vehicle.companion_mode_allowed(safety_mode));
        EXPECT_EQ(vehicle.companion_set_mode(safety_mode), Result::ACCEPTED) << "mode " << unsigned(safety_mode);
        EXPECT_EQ(vehicle.mode, safety_mode);
        EXPECT_EQ(vehicle.mode_reason, ModeReason::DDS_COMMAND);
        EXPECT_EQ(reason(), Reason::COMPANION_MODE_CHANGE);
    }
    EXPECT_EQ(vehicle.set_mode_calls, 3);

    // from its own safety mode the companion selects a different safety
    // mode, but not GUIDED or AUTO
    ASSERT_EQ(vehicle.mode, MODE_LAND);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_AUTO), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
}

// the companion never replaces a mode of the pilot, the station, a failsafe
// or the autopilot: each reason of ModeReason but the two of the companion
TEST_F(CompanionControl, CompanionReplacesOnlyItsOwnSafetyMode)
{
    for (uint8_t number = 0; number <= uint8_t(ModeReason::COMPANION_COMMAND); number++) {
        const ModeReason why = ModeReason(number);
        const bool own = why == ModeReason::DDS_COMMAND || why == ModeReason::COMPANION_COMMAND;
        select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
        select_mode(MODE_LOITER, why);
        ASSERT_FALSE(vehicle.in_control());
        EXPECT_EQ(vehicle.companion_mode_allowed(MODE_RTL), own) << "reason " << unsigned(number);
        EXPECT_EQ(vehicle.companion_mode_class_allowed(true), own) << "reason " << unsigned(number);
        EXPECT_FALSE(vehicle.companion_mode_class_allowed(false)) << "reason " << unsigned(number);
        if (own) {
            continue;
        }
        EXPECT_EQ(vehicle.companion_set_mode(MODE_RTL), Result::DENIED) << "reason " << unsigned(number);
        EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED) << "reason " << unsigned(number);
        EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::DENIED) << "reason " << unsigned(number);
        EXPECT_EQ(vehicle.mode, MODE_LOITER);
        EXPECT_EQ(vehicle.mode_reason, why);
    }
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

// a failsafe can also select GUIDED (the fence action of a Plane). The
// companion does not stop it with a mode
TEST_F(CompanionControl, GuidedOfAFailsafeIsNotReplaced)
{
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    select_mode(MODE_GUIDED, ModeReason::FENCE_BREACHED);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);

    // GUIDED of the station: permitted
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_LOITER));
}

// R2: the companion gets no control in a GUIDED that a safety reason
// selected: a setpoint does not change its target, and the end of the
// companion does not stop it
TEST_F(CompanionControl, NoControlInGuidedOfASafetyReason)
{
    const ModeReason safety[] {
        ModeReason::RADIO_FAILSAFE, ModeReason::BATTERY_FAILSAFE, ModeReason::GCS_FAILSAFE,
        ModeReason::EKF_FAILSAFE, ModeReason::GPS_GLITCH, ModeReason::FENCE_BREACHED,
        ModeReason::TERRAIN_FAILSAFE, ModeReason::AVOIDANCE, ModeReason::TERMINATE,
        ModeReason::CRASH_FAILSAFE, ModeReason::VTOL_FAILED_TRANSITION, ModeReason::VTOL_FAILED_TAKEOFF,
        ModeReason::FAILSAFE, ModeReason::BAD_DEPTH, ModeReason::LEAK_FAILSAFE,
        ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND, ModeReason::DEADRECKON_FAILSAFE,
        ModeReason::MODE_TAKEOFF_FAILSAFE, ModeReason::FENCE_REENABLE,
    };
    for (uint8_t number = 0; number <= uint8_t(ModeReason::COMPANION_COMMAND); number++) {
        const ModeReason why = ModeReason(number);
        bool control = true;
        for (const ModeReason s : safety) {
            control &= s != why;
        }
        select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        select_mode(MODE_GUIDED, why);
        EXPECT_EQ(vehicle.in_control(), control) << "reason " << unsigned(number);
        EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN),
                  control ? Result::ACCEPTED : Result::NOT_READY) << "reason " << unsigned(number);
    }
}

TEST_F(CompanionControl, FenceTakesGuidedFromTheCompanion)
{
    use_cutoff_channel();
    beat();
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    const uint16_t velocity_calls = vehicle.velocity_calls;

    // the vehicle is in GUIDED already: only the reason changes
    vehicle.set_mode(MODE_GUIDED, ModeReason::FENCE_BREACHED);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    expect_each_setpoint(Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    EXPECT_EQ(vehicle.velocity_calls, velocity_calls);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::FAILSAFE);

    // the stream, the heartbeat, the link and the cut-off do not stop the
    // target of the fence
    advance_ms(6000);
    vehicle.note_link_lost();
    advance_ms(100);
    vehicle.rc_pwm[6] = 1900;
    advance_ms(100);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    switch_cutoff_off();

    // the station selects GUIDED again
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

// a failsafe continues the landing of the companion with no new reason. The
// companion cannot stop that landing
TEST_F(CompanionControl, ActiveFailsafeOwnsTheSafetyModeOfTheCompanion)
{
    ASSERT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    ASSERT_TRUE(vehicle.companion_mode_allowed(MODE_LOITER));

    vehicle.failsafe = true;
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::DENIED);
    EXPECT_EQ(vehicle.mode, MODE_LAND);

    // in GUIDED the vehicle continued with the companion: it can still land
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
}

// the watchdog runs each 50 ms. The rule sees a mode change before that
TEST_F(CompanionControl, ModeRuleReadsTheVehicleNow)
{
    ASSERT_TRUE(vehicle.in_control());
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
    EXPECT_EQ(vehicle.companion_set_mode(MODE_RTL), Result::DENIED);

    // the MAVLink link selects a mode with no call of the front door
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(reason(), Reason::COMPANION_MODE_CHANGE);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));

    // no vehicle: no mode
    vehicle.have_vehicle = false;
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
    EXPECT_FALSE(vehicle.companion_mode_class_allowed(true));
}

// the companion is lost and the vehicle holds in GUIDED: no control, no mode
TEST_F(CompanionControl, LostCompanionSelectsNoMode)
{
    lose_heartbeat();
    ASSERT_EQ(vehicle.mode, MODE_GUIDED);
    ASSERT_FALSE(vehicle.in_control());
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    beat();
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
}

// the loss action has the reason of a failsafe: a companion that comes back
// does not stop it
TEST_F(CompanionControl, LossActionIsNotReplaced)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    lose_heartbeat();
    ASSERT_EQ(vehicle.mode, MODE_RTL);
    advance_with_heartbeat_ms(200);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
}

TEST_F(CompanionControl, OnTheGroundOnlySafetyModesAndGuided)
{
    vehicle.set_mode(MODE_STABILIZE, ModeReason::RC_COMMAND);
    hal.util->set_soft_armed(false);
    advance_ms(50);
    for (const uint8_t mode : { MODE_GUIDED, MODE_LOITER, MODE_RTL, MODE_LAND }) {
        EXPECT_TRUE(vehicle.companion_mode_allowed(mode)) << "mode " << unsigned(mode);
        EXPECT_EQ(vehicle.companion_set_mode(mode), Result::ACCEPTED) << "mode " << unsigned(mode);
        EXPECT_EQ(vehicle.mode, mode);
    }
    EXPECT_EQ(vehicle.set_mode_calls, 4);
    for (const uint8_t mode : { MODE_AUTO, MODE_STABILIZE, uint8_t(99) }) {
        EXPECT_FALSE(vehicle.companion_mode_allowed(mode)) << "mode " << unsigned(mode);
        EXPECT_EQ(vehicle.companion_set_mode(mode), Result::DENIED) << "mode " << unsigned(mode);
        EXPECT_EQ(vehicle.mode, MODE_LAND);
    }
    EXPECT_TRUE(vehicle.companion_mode_class_allowed(true));
    EXPECT_FALSE(vehicle.companion_mode_class_allowed(false));
    EXPECT_EQ(vehicle.set_mode_calls, 4);

    // the vehicle refuses the mode
    vehicle.mode_change_works = false;
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.set_mode_calls, 5);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
}

// a repeat of the present mode would write the reason of the companion: the
// mode would then have a new owner
TEST_F(CompanionControl, PresentModeIsRefusedAndKeepsItsOwner)
{
    // on the ground: GUIDED of the station, LOITER of the pilot
    hal.util->set_soft_armed(false);
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_GUIDED));
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.mode_reason, ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.arm_method_allowed(AP_Arming::Method::RUDDER));
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
    EXPECT_EQ(vehicle.mode_reason, ModeReason::RC_COMMAND);

    // in flight: its own mode
    hal.util->set_soft_armed(true);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
    EXPECT_EQ(vehicle.set_mode_calls, 1);

    // the pilot selects the same mode: the companion does not leave it
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
}

// a safety mode that the companion selected before the arm is the mode in
// which the pilot armed. In flight it is not the mode of the companion
TEST_F(CompanionControl, ModeFromBeforeTheArmIsNotTheModeOfTheCompanion)
{
    vehicle.set_mode(MODE_STABILIZE, ModeReason::RC_COMMAND);
    hal.util->set_soft_armed(false);
    advance_ms(50);
    ASSERT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    ASSERT_EQ(vehicle.mode_reason, ModeReason::DDS_COMMAND);

    // before and after the first run of the watchdog
    hal.util->set_soft_armed(true);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
    advance_with_heartbeat_ms(5000);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_RTL), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);

    // the same mode, selected in flight with control: its own mode
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_RTL), Result::ACCEPTED);
}

// the last run of the watchdog can be older than the last mode change. The
// mode rule compares the two
TEST_F(CompanionControl, NewModeOfTheCompanionBelongsToItAtOnce)
{
    // no mode change after the arm. Then the MAVLink link of the companion
    // selects LOITER. The front door does not see that selection
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));

    struct {
        uint8_t mode;
        ModeReason why;
    } const armed_in[] {
        { MODE_LOITER, ModeReason::RC_COMMAND },            // the same mode, a new reason
        { MODE_GUIDED, ModeReason::COMPANION_COMMAND },     // the same reason, a new mode
    };
    for (const auto &before : armed_in) {
        hal.util->set_soft_armed(false);
        select_mode(before.mode, before.why);
        hal.util->set_soft_armed(true);
        advance_with_heartbeat_ms(50);
        vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
        EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_RTL)) << "mode " << unsigned(before.mode);
    }

    // a selection just before the arm is a mode from before the arm
    hal.util->set_soft_armed(false);
    select_mode(MODE_STABILIZE, ModeReason::RC_COMMAND);
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    hal.util->set_soft_armed(true);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
}

// only a safety mode can be the own mode of the companion in flight
TEST_F(CompanionControl, AutoIsNeverTheModeOfTheCompanion)
{
    select_mode(MODE_AUTO, ModeReason::COMPANION_COMMAND);
    ASSERT_FALSE(vehicle.in_control());
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
}

// the switch goes off after 0.5 s. The mode rule follows it
TEST_F(CompanionControl, ModeRuleFollowsTheCutoffFilter)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(400);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    advance_with_heartbeat_ms(200);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_LOITER));
}

// ---------------------------------------------------------------------------
// owner rulings R2, R3 of 2026-12-23: when the companion changes the mission
// ---------------------------------------------------------------------------

// each combination of the nine inputs
TEST(MissionRule, CompleteTable)
{
    // armed, in the mission, no safety reason. The index bits from the left:
    // landing sequence, failsafe, restored
    const char *const in_mission = "11101000";
    uint16_t count = 0;
    for (uint16_t bits = 0; bits < 512; bits++) {
        AP_ExternalControl::MissionRule rule {};
        rule.operator_segment = (bits & 256) != 0;
        rule.on_ground = (bits & 128) != 0;
        rule.cut_off = (bits & 64) != 0;
        rule.armed = (bits & 32) != 0;
        rule.flies_mission = (bits & 16) != 0;
        rule.safety_reason = (bits & 8) != 0;
        rule.landing_sequence = (bits & 4) != 0;
        rule.failsafe = (bits & 2) != 0;
        rule.restored = (bits & 1) != 0;
        bool expected = !rule.cut_off;
        if (rule.armed && rule.flies_mission) {
            expected = expected && !rule.safety_reason && !rule.on_ground && !rule.operator_segment && in_mission[bits & 7] == '1';
        }
        EXPECT_EQ(AP_ExternalControl::companion_mission_rule(rule), expected) << "inputs " << unsigned(bits);
        count += expected ? 1 : 0;
    }
    // 52 in the air. On the ground the 48 with no armed vehicle in the mission.
    // With a target of the operator in the segment these 48, two times
    EXPECT_EQ(count, 196);
}

// each reason of ModeReason, in AUTO and in a return
TEST_F(CompanionControl, MissionOfAFailsafeIsNotChanged)
{
    const ModeReason safety[] {
        ModeReason::RADIO_FAILSAFE, ModeReason::BATTERY_FAILSAFE, ModeReason::GCS_FAILSAFE,
        ModeReason::EKF_FAILSAFE, ModeReason::GPS_GLITCH, ModeReason::FENCE_BREACHED,
        ModeReason::TERRAIN_FAILSAFE, ModeReason::AVOIDANCE, ModeReason::TERMINATE,
        ModeReason::CRASH_FAILSAFE, ModeReason::VTOL_FAILED_TRANSITION, ModeReason::VTOL_FAILED_TAKEOFF,
        ModeReason::FAILSAFE, ModeReason::BAD_DEPTH, ModeReason::LEAK_FAILSAFE,
        ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND, ModeReason::DEADRECKON_FAILSAFE,
        ModeReason::MODE_TAKEOFF_FAILSAFE, ModeReason::FENCE_REENABLE,
    };
    vehicle.is_landed = false;
    for (uint8_t number = 0; number <= uint8_t(ModeReason::COMPANION_COMMAND); number++) {
        const ModeReason why = ModeReason(number);
        bool allowed = true;
        for (const ModeReason s : safety) {
            allowed &= s != why;
        }
        vehicle.set_mode(MODE_AUTO, why);
        EXPECT_EQ(vehicle.companion_mission_change_allowed(), allowed) << "reason " << unsigned(number);
        // a return that does not use the mission, and one that does
        vehicle.set_mode(MODE_RTL, why);
        EXPECT_TRUE(vehicle.companion_mission_change_allowed()) << "reason " << unsigned(number);
        vehicle.rtl_uses_mission = true;
        const bool restored = why == ModeReason::AVOIDANCE_RECOVERY || why == ModeReason::RADIO_FAILSAFE_RECOVERY ||
                              why == ModeReason::FENCE_RETURN_PREVIOUS_MODE;
        EXPECT_EQ(vehicle.companion_mission_change_allowed(), allowed && !restored) << "reason " << unsigned(number);
        vehicle.rtl_uses_mission = false;
        // on the ground
        vehicle.set_mode(MODE_AUTO, why);
        hal.util->set_soft_armed(false);
        EXPECT_TRUE(vehicle.companion_mission_change_allowed()) << "reason " << unsigned(number);
        hal.util->set_soft_armed(true);

        // the mode rule uses the same list: a segment of that mission
        vehicle.segment_active = true;
        EXPECT_EQ(vehicle.companion_mode_allowed(MODE_LOITER), allowed) << "reason " << unsigned(number);
        vehicle.segment_active = false;
    }
}

// a failsafe that lets the mission of the pilot continue. In the landing
// sequence that is the action of the failsafe
TEST_F(CompanionControl, MissionThatAFailsafeContinues)
{
    vehicle.is_landed = false;
    vehicle.segment_active = true;
    select_mode(MODE_AUTO, ModeReason::RC_COMMAND);
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
    vehicle.failsafe = true;
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_LOITER));
    vehicle.landing_sequence = true;
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    vehicle.failsafe = false;
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_LOITER));

    // AUTO again after an avoidance: refused with one more sign
    vehicle.landing_sequence = false;
    select_mode(MODE_AUTO, ModeReason::AVOIDANCE_RECOVERY);
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
    vehicle.failsafe = true;
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
    // the pilot selects AUTO
    select_mode(MODE_AUTO, ModeReason::RC_COMMAND);
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
}

// The vehicle waits on the ground in its mission, armed, for example after a
// payload release that failed. Only a person starts it again
TEST_F(CompanionControl, NoMissionChangeOnTheGroundInTheMission)
{
    for (const ModeReason why : { ModeReason::GCS_COMMAND, ModeReason::RC_COMMAND }) {
        vehicle.is_landed = true;
        select_mode(MODE_AUTO, why);
        EXPECT_FALSE(vehicle.companion_mission_change_allowed());
        // after the take-off
        vehicle.is_landed = false;
        EXPECT_TRUE(vehicle.companion_mission_change_allowed());
        // after the landing, at once
        vehicle.is_landed = true;
        EXPECT_FALSE(vehicle.companion_mission_change_allowed());
        // a mode that does not fly the mission starts no item
        select_mode(MODE_LOITER, why);
        EXPECT_TRUE(vehicle.companion_mission_change_allowed());
        select_mode(MODE_GUIDED, why);
        EXPECT_TRUE(vehicle.companion_mission_change_allowed());
        // the disarmed vehicle: each preparation of a flight
        select_mode(MODE_AUTO, why);
        hal.util->set_soft_armed(false);
        EXPECT_TRUE(vehicle.companion_mission_change_allowed());
        hal.util->set_soft_armed(true);
    }
}

TEST_F(CompanionControl, CutoffRefusesEachMissionChange)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    // at once, before the watchdog runs, in each mode
    for (const uint8_t mode : { MODE_GUIDED, MODE_AUTO, MODE_RTL }) {
        vehicle.set_mode(mode, ModeReason::GCS_COMMAND);
        EXPECT_FALSE(vehicle.companion_mission_change_allowed()) << "mode " << unsigned(mode);
    }
    hal.util->set_soft_armed(false);
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
    advance_with_heartbeat_ms(50);
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(400);
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
    advance_with_heartbeat_ms(200);
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());

    // no vehicle: no mission change
    vehicle.have_vehicle = false;
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
}

// ---------------------------------------------------------------------------
// owner ruling 2026-12-23: who arms in a GUIDED that the companion selected
// ---------------------------------------------------------------------------

TEST(ArmMethodRule, CompleteTable)
{
    // the sticks, a switch, a button, and the arm with no person
    const AP_Arming::Method refused[] {
        AP_Arming::Method::RUDDER, AP_Arming::Method::AUXSWITCH,
        AP_Arming::Method::TOYMODE, AP_Arming::Method::AUTO_ARM_ONCE,
    };
    for (uint8_t number = 0; number <= uint8_t(AP_Arming::Method::UNKNOWN); number++) {
        const AP_Arming::Method method = AP_Arming::Method(number);
        bool allowed = true;
        for (const AP_Arming::Method m : refused) {
            allowed &= m != method;
        }
        EXPECT_EQ(AP_ExternalControl::arm_method_rule(true, method), allowed) << "method " << unsigned(number);
        EXPECT_TRUE(AP_ExternalControl::arm_method_rule(false, method)) << "method " << unsigned(number);
    }
    EXPECT_TRUE(AP_ExternalControl::arm_method_rule(true, AP_Arming::Method::MAVLINK));
}

// ---------------------------------------------------------------------------
// S-123, R2: who takes the GUIDED of a fence action after the fence is off
// ---------------------------------------------------------------------------

TEST(FenceMode, OnlyAPersonTakesTheModeAfterTheFenceIsOff)
{
    const ModeReason persons[] {
        ModeReason::RC_COMMAND, ModeReason::AUX_FUNCTION, ModeReason::THROTTLE_LAND_ESCAPE,
        ModeReason::TOY_MODE, ModeReason::FRSKY_COMMAND, ModeReason::GCS_COMMAND,
    };
    for (uint8_t present = 0; present <= uint8_t(ModeReason::COMPANION_COMMAND); present++) {
        for (uint8_t selected = 0; selected <= uint8_t(ModeReason::COMPANION_COMMAND); selected++) {
            bool person = false;
            for (const ModeReason p : persons) {
                person |= p == ModeReason(selected);
            }
            // a fence action that is not complete (FENCE_BREACHED) keeps the mode
            const bool expected = ModeReason(present) == ModeReason::FENCE_REENABLE && person;
            EXPECT_EQ(AP_ExternalControl::person_takes_mode_of_fence(ModeReason(present), ModeReason(selected)), expected)
                << "present " << unsigned(present) << " selected " << unsigned(selected);
        }
    }
}

TEST_F(CompanionControl, PilotDoesNotArmInGuidedOfTheCompanion)
{
    const AP_Arming::Method sticks = AP_Arming::Method::RUDDER;
    const AP_Arming::Method station = AP_Arming::Method::MAVLINK;
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    hal.util->set_soft_armed(false);
    advance_ms(50);
    EXPECT_TRUE(vehicle.arm_method_allowed(sticks));

    for (const ModeReason why : { ModeReason::DDS_COMMAND, ModeReason::COMPANION_COMMAND }) {
        vehicle.set_mode(MODE_GUIDED, why);
        EXPECT_FALSE(vehicle.arm_method_allowed(sticks));
        EXPECT_FALSE(vehicle.arm_method_allowed(AP_Arming::Method::AUXSWITCH));
        EXPECT_TRUE(vehicle.arm_method_allowed(station));
    }

    // the pilot, the station or the boot selects a mode, also GUIDED again
    for (const ModeReason why : { ModeReason::RC_COMMAND, ModeReason::AUX_FUNCTION, ModeReason::GCS_COMMAND, ModeReason::INITIALISED }) {
        ASSERT_EQ(vehicle.companion_set_mode(MODE_LAND), Result::ACCEPTED);
        ASSERT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::ACCEPTED);
        ASSERT_FALSE(vehicle.arm_method_allowed(sticks));
        vehicle.set_mode(MODE_GUIDED, why);
        EXPECT_TRUE(vehicle.arm_method_allowed(sticks)) << "reason " << unsigned(why);
    }

    // a safety mode of the companion does not stop the arm of the pilot
    ASSERT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    EXPECT_TRUE(vehicle.arm_method_allowed(sticks));
}

TEST_F(CompanionControl, CompanionModeIsCutOffWhileCutOff)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_LOITER));

    vehicle.rc_pwm[6] = 1900;
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::CUT_OFF);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::CUT_OFF);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LOITER));
    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::CUT_OFF);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LAND), Result::CUT_OFF);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_GUIDED));
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.status().last_result, Result::CUT_OFF);
    // a mode that is not the present mode: only the cut-off refuses it
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_LAND));
    EXPECT_FALSE(vehicle.companion_mode_class_allowed(true));
}

// the companion changes its own safety mode in flight, but not with the
// cut-off on. The MAVLink gate uses these two functions
TEST_F(CompanionControl, OwnSafetyModeIsCutOffWhileCutOff)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));
    ASSERT_TRUE(vehicle.companion_mode_class_allowed(true));

    vehicle.rc_pwm[6] = 1900;
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
    EXPECT_FALSE(vehicle.companion_mode_class_allowed(true));
}

// ---------------------------------------------------------------------------
// S-125: arm and disarm for the companion
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, CompanionNeverArms)
{
    hal.util->set_soft_armed(false);
    advance_ms(50);
    EXPECT_EQ(vehicle.companion_arm(true), Result::DENIED);
    EXPECT_EQ(vehicle.status().last_result, Result::DENIED);
    EXPECT_EQ(vehicle.status().rejected_count, 1U);

    hal.util->set_soft_armed(true);
    EXPECT_EQ(vehicle.companion_arm(true), Result::DENIED);

    // the refusal of the arm comes before the cut-off
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    EXPECT_EQ(vehicle.companion_arm(true), Result::DENIED);

    EXPECT_EQ(vehicle.arm_calls, 0);
    EXPECT_EQ(vehicle.status().rejected_count, 3U);
}

TEST_F(CompanionControl, ArmRequestOfAThreadIsDenied)
{
    bool result = true;
    ASSERT_TRUE(vehicle.queue_arm_request(true));
    // nothing occurs in the thread of the request
    EXPECT_FALSE(vehicle.take_arm_result(result));

    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
    // the result goes out one time
    EXPECT_FALSE(vehicle.take_arm_result(result));
    EXPECT_EQ(vehicle.arm_calls, 0);
    EXPECT_EQ(vehicle.status().last_result, Result::DENIED);
}

TEST_F(CompanionControl, CompanionDisarmOnlyWhenLanded)
{
    // in flight
    vehicle.is_landed = false;
    EXPECT_EQ(vehicle.companion_arm(false), Result::DENIED);
    EXPECT_EQ(vehicle.disarm_calls, 0);

    // on the ground, the disarm checks fail
    vehicle.is_landed = true;
    vehicle.disarm_works = false;
    EXPECT_EQ(vehicle.companion_arm(false), Result::DENIED);
    EXPECT_EQ(vehicle.disarm_calls, 1);
    EXPECT_TRUE(hal.util->get_soft_armed());

    // on the ground: the method DDS, with the disarm checks. Never forced
    vehicle.disarm_works = true;
    EXPECT_EQ(vehicle.companion_arm(false), Result::ACCEPTED);
    EXPECT_EQ(vehicle.disarm_calls, 2);
    EXPECT_EQ(vehicle.last_disarm_method, AP_Arming::Method::DDS);
    EXPECT_TRUE(vehicle.last_disarm_checks);
    EXPECT_FALSE(hal.util->get_soft_armed());
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::DISARMED);
}

TEST_F(CompanionControl, CompanionDisarmIsCutOffWhileCutOff)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    EXPECT_EQ(vehicle.companion_arm(false), Result::CUT_OFF);
    EXPECT_EQ(vehicle.disarm_calls, 0);
    EXPECT_TRUE(hal.util->get_soft_armed());
}

TEST_F(CompanionControl, DisarmRequestOfAThreadIsCarriedOut)
{
    bool result = false;
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    EXPECT_EQ(vehicle.disarm_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.disarm_calls, 1);
    EXPECT_EQ(vehicle.last_disarm_method, AP_Arming::Method::DDS);
    EXPECT_TRUE(vehicle.last_disarm_checks);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_TRUE(result);
    EXPECT_EQ(vehicle.arm_calls, 0);
}

TEST_F(CompanionControl, OnlyOneArmRequestAtATime)
{
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    EXPECT_FALSE(vehicle.queue_arm_request(true));
    advance_with_heartbeat_ms(50);
    bool result = false;
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_TRUE(result);
    // the next request is accepted again
    EXPECT_TRUE(vehicle.queue_arm_request(false));
}

TEST_F(CompanionControl, AbandonedArmRequestIsNotCarriedOut)
{
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    vehicle.abandon_arm_request();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.disarm_calls, 0);
    bool result = false;
    EXPECT_FALSE(vehicle.take_arm_result(result));
    // a new request starts again from nothing
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.disarm_calls, 1);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_TRUE(result);
}

TEST_F(CompanionControl, ArmResultGoesOnlyToItsOwnRequest)
{
    // EC-16: while the main thread disarms for request 1, the other thread
    // gives up and queues request 2 (an arm)
    vehicle.abandon_inside_disarm = true;
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.disarm_calls, 1);
    // request 2 has no result yet: the result "true" was for request 1
    bool result = true;
    EXPECT_FALSE(vehicle.take_arm_result(result));
    // the main thread then does request 2: the companion never arms
    advance_ms(50);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
    EXPECT_EQ(vehicle.arm_calls, 0);
}

// watchdog fault: a disarm request that waits longer than the heartbeat
// time limit. The thread of the companion reads no heartbeat in that time
TEST_F(CompanionControl, SlowDisarmDoesNotTripTheHeartbeatWatchdog)
{
    advance_with_heartbeat_ms(1000);
    // the disarm takes 6 s and the disarm checks fail: the vehicle stays armed
    vehicle.disarm_delay_ms = 6000;
    vehicle.disarm_works = false;
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    now_us += 50 * 1000ULL;
    vehicle.time_us = now_us;
    vehicle.update();
    // the clock of the test continues from the end of the disarm
    now_us = vehicle.time_us;
    EXPECT_EQ(vehicle.disarm_calls, 1);
    bool result = true;
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::NONE);

    // the watchdog still acts after the request
    vehicle.disarm_delay_ms = 0;
    advance_ms(4900);
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(100);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(CompanionControl, SlowDisarmKeepsAHeartbeatThatCameInIt)
{
    advance_with_heartbeat_ms(1000);
    vehicle.disarm_delay_ms = 3000;
    vehicle.disarm_works = false;
    // a different thread gives a heartbeat at the end of the disarm
    vehicle.beat_inside_disarm = ++heartbeat_counter;
    ASSERT_TRUE(vehicle.queue_arm_request(false));
    now_us += 50 * 1000ULL;
    vehicle.time_us = now_us;
    vehicle.update();
    now_us = vehicle.time_us;
    vehicle.disarm_delay_ms = 0;
    vehicle.beat_inside_disarm = 0;
    // that heartbeat does not move into the future: the watchdog counts from it
    advance_ms(5000);
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

// ---------------------------------------------------------------------------
// S-126: the companion asks for control
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, RequestTextAtMostEachTenSeconds)
{
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    ASSERT_FALSE(vehicle.in_control());
    const uint16_t changes_before = changes();

    EXPECT_TRUE(vehicle.request_control());
    EXPECT_EQ(vehicle.request_texts, 1);
    EXPECT_FALSE(vehicle.request_control());
    advance_ms(9999);
    EXPECT_FALSE(vehicle.request_control());
    EXPECT_EQ(vehicle.request_texts, 1);
    advance_ms(1);
    EXPECT_TRUE(vehicle.request_control());
    EXPECT_EQ(vehicle.request_texts, 2);
    EXPECT_FALSE(vehicle.request_control());
    EXPECT_EQ(vehicle.request_texts, 2);

    // the request changes no state
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_EQ(changes(), changes_before);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
    EXPECT_EQ(vehicle.set_mode_calls, 0);

    // also in control the request changes nothing
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    advance_with_heartbeat_ms(10000, 1000);
    const uint16_t changes_in_control = changes();
    EXPECT_TRUE(vehicle.request_control());
    EXPECT_EQ(vehicle.request_texts, 3);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), changes_in_control);
}

// ---------------------------------------------------------------------------
// the setpoint watchdog
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, StaleStreamHoldsAndTheCompanionKeepsControl)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(reason(), Reason::NONE);

    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    EXPECT_TRUE(vehicle.in_control());

    // the hold is commanded one time
    advance_with_heartbeat_ms(3000);
    EXPECT_EQ(vehicle.hold_calls, 1);

    // a new setpoint continues, and the watchdog watches it again
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.hold_calls, 2);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(CompanionControl, FailedHoldIsCommandedOneTime)
{
    vehicle.hold_works = false;
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(CompanionControl, FreshSetpointsKeepTheWatchdogQuiet)
{
    for (uint8_t i = 0; i < 100; i++) {
        vehicle.note_setpoint(Setpoint::ATTITUDE, true);
        advance_with_heartbeat_ms(100);
    }
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.status().accepted_count, 100U);
}

TEST_F(CompanionControl, GoToTargetNeverTimesOut)
{
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    advance_with_heartbeat_ms(60000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(CompanionControl, GoToTargetAfterAStreamStopsTheWatchdog)
{
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(200);
    vehicle.note_setpoint(Setpoint::GLOBAL_POSITION, false);
    advance_with_heartbeat_ms(5000);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// the station has the higher rank: its newer target stays when the stream of
// the companion stops
TEST_F(CompanionControl, NewerTargetOfTheStationStays)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(300);
    vehicle.note_guided_target();
    advance_with_heartbeat_ms(3000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);

    // the station gives the control back, and the watchdog sees the stream
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.hold_calls, 0);
    advance_with_heartbeat_ms(100);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
}

TEST_F(CompanionControl, CutoffDoesNotStopTheTargetOfTheStation)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    for (const bool stream : {false, true}) {
        const auto sp = stream ? velocity(1, 0, 0) : position(0, 0, -10);
        ASSERT_EQ(vehicle.companion_trajectory(sp), Result::ACCEPTED);
        vehicle.note_guided_target();
        vehicle.rc_pwm[6] = 1900;
        advance_with_heartbeat_ms(100);
        EXPECT_EQ(vehicle.hold_calls, 0);
        EXPECT_FALSE(vehicle.in_control());
        // the end of the cut-off gives no control: a person flies
        switch_cutoff_off();
        EXPECT_FALSE(vehicle.in_control());
        EXPECT_EQ(reason(), Reason::OTHER_TARGET);
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        ASSERT_TRUE(vehicle.in_control());
    }
}

// Vortex (owner ruling of 2026-12-25): a person flies. The companion can stop
TEST_F(CompanionControl, NoLossActionWithATargetOfTheStation)
{
    config.loss_action = LossAction::RTL;
    config.loss_wait_s = 10;
    reconfigure();
    for (const LossAction action : {LossAction::HOLD, LossAction::RTL, LossAction::LAND}) {
        config.loss_action = action;
        reconfigure();
        ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
        beat();
        vehicle.note_guided_target();
        advance_ms(1000);
        vehicle.note_link_lost();
        advance_ms(60000);
        EXPECT_EQ(vehicle.hold_calls, 0);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        EXPECT_EQ(vehicle.land_calls, 0);
        EXPECT_EQ(vehicle.mode, MODE_GUIDED);
        EXPECT_FALSE(vehicle.in_control());
        EXPECT_EQ(reason(), Reason::OTHER_TARGET);
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        ASSERT_TRUE(vehicle.in_control());
    }
}

// a companion with control is guarded again after the station gave it back
TEST_F(CompanionControl, LossActionAfterTheControlCameBack)
{
    vehicle.note_guided_target();
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    lose_heartbeat();
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

// Vortex: a wrong value of DDS_SP_TIMEOUT in flight does not switch the
// watchdog off. The default operates
TEST_F(CompanionControl, SetpointWatchdogIsNeverOff)
{
    int16_t holds = 0;
    for (const int16_t wrong : { 0, -1, INT16_MIN, 1001, 10000, INT16_MAX }) {
        // a good value that is not the default was there before
        config.setpoint_timeout_ms = 900;
        reconfigure();
        vehicle.note_setpoint(Setpoint::VELOCITY, true);
        advance_with_heartbeat_ms(50);
        config.setpoint_timeout_ms = wrong;
        reconfigure();
        advance_with_heartbeat_ms(450);
        EXPECT_EQ(vehicle.hold_calls, holds) << wrong;
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.hold_calls, ++holds) << wrong;
        EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT) << wrong;
        EXPECT_TRUE(vehicle.in_control()) << wrong;
    }
    // the largest good value operates
    config.setpoint_timeout_ms = 1000;
    reconfigure();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.hold_calls, holds);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, holds + 1);
}

TEST_F(CompanionControl, SetpointWatchdogActsOnlyInControl)
{
    // disarmed
    hal.util->set_soft_armed(false);
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.hold_calls, 0);

    // armed in LOITER
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    hal.util->set_soft_armed(true);
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.hold_calls, 0);

    // armed in AUTO with no segment
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_NE(reason(), Reason::SETPOINT_TIMEOUT);
}

// a stream left from an earlier control does not trip the watchdog at the
// next start of control. A stream that continues after the start is watched
TEST_F(CompanionControl, StreamStartedOnTheGroundIsWatchedOnceArmed)
{
    hal.util->set_soft_armed(false);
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
    // the stream stops
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
}

TEST_F(CompanionControl, OldStreamDoesNotTripTheWatchdogAfterRearming)
{
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    hal.util->set_soft_armed(false);
    advance_with_heartbeat_ms(2000);
    hal.util->set_soft_armed(true);
    advance_with_heartbeat_ms(1000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(CompanionControl, ConfigChangeTakesEffectWhileRunning)
{
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(300);
    EXPECT_EQ(vehicle.hold_calls, 0);

    config.setpoint_timeout_ms = 200;
    reconfigure();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(CompanionControl, RejectedSetpointsDoNotFeedTheWatchdog)
{
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    // the companion continues to send, but the vehicle refuses each setpoint
    for (uint8_t i = 0; i < 12; i++) {
        vehicle.note_rejected(Result::INVALID);
        advance_with_heartbeat_ms(50);
    }
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
}

// ---------------------------------------------------------------------------
// S-122: the heartbeat watchdog and the loss action
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, HeartbeatLossHoldsByDefault)
{
    advance_with_heartbeat_ms(1000);
    advance_ms(5000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);

    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);

    // not in control: each setpoint is NOT_READY
    expect_each_setpoint(Result::NOT_READY);
    expect_no_setpoint_reached_the_vehicle();
    advance_ms(1000);
    EXPECT_FALSE(vehicle.in_control());

    // the next valid heartbeat gives the control back
    beat();
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(CompanionControl, CompanionThatNeverSendsAHeartbeatLosesControl)
{
    // the station flies in GUIDED for 60 s. Then the companion sends a
    // setpoint with no heartbeat: the watchdog counts from that setpoint. A
    // position target is not a stream, so the setpoint watchdog does not act
    advance_ms(60000);
    ASSERT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), Result::ACCEPTED);
    advance_ms(2000);
    // the next setpoint does not move the time
    ASSERT_EQ(vehicle.companion_trajectory(position(0, 0, -11)), Result::ACCEPTED);
    advance_ms(3000);
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_FALSE(vehicle.status().heartbeat_seen);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// the station or the pilot flies the vehicle in GUIDED and there is no
// companion: no loss action stops the target of the station
TEST_F(CompanionControl, NoLossActionWithNoCompanion)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    advance_ms(60000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(reason(), Reason::NONE);

    // also when the DDS link stops, and with companion control off
    vehicle.note_link_lost();
    advance_ms(100);
    config.companion_enabled = false;
    config.companion_running = false;
    reconfigure();
    advance_ms(60000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(reason(), Reason::NONE);
}

// the companion stopped while the pilot flew. The station then selects
// GUIDED for its own target
TEST_F(CompanionControl, NoLossActionWhenTheCompanionStoppedBeforeGuided)
{
    advance_with_heartbeat_ms(1000);
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(5100);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(60000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_NE(reason(), Reason::HEARTBEAT_LOST);

    // its last heartbeat was not too old at the start of control: the loss
    // action occurs
    beat();
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(4000);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(5100);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

// a command that flies the vehicle also shows the companion
TEST_F(CompanionControl, CommandWithNoHeartbeatIsWatched)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    advance_ms(10000);
    ASSERT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    advance_ms(5000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(CompanionControl, HeartbeatLossRtl)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    lose_heartbeat();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_TRUE(vehicle.last_rtl_smart);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
    // the mode change of the loss action does not change the reason
    advance_ms(500);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(CompanionControl, HeartbeatLossRtlFallsBackToLand)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.rtl_works = false;
    lose_heartbeat();
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(CompanionControl, HeartbeatLossRtlFallsBackToHoldWhenNothingElseWorks)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.rtl_works = false;
    vehicle.land_works = false;
    lose_heartbeat();
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(CompanionControl, HeartbeatLossLand)
{
    config.loss_action = LossAction::LAND;
    reconfigure();
    lose_heartbeat();
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(CompanionControl, HeartbeatLossLandFallsBackToHold)
{
    config.loss_action = LossAction::LAND;
    reconfigure();
    vehicle.land_works = false;
    lose_heartbeat();
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// the vehicle stays in GUIDED after the hold: the loss action still occurs
// one time only
TEST_F(CompanionControl, LossActionIsTakenOnce)
{
    lose_heartbeat();
    advance_ms(30000);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_FALSE(vehicle.in_control());
}

TEST_F(CompanionControl, HeartbeatLossAfterASetpointTimeout)
{
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(600);
    ASSERT_EQ(vehicle.hold_calls, 1);
    ASSERT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    lose_heartbeat();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(vehicle.hold_calls, 2);
}

// the state "companion lost" also ends when the vehicle enters GUIDED again
TEST_F(CompanionControl, NewEntryIntoGuidedEndsTheLoss)
{
    lose_heartbeat();
    ASSERT_FALSE(vehicle.in_control());
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    // the companion did not come back: the station flies in GUIDED, with no
    // second loss action
    advance_ms(30000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 1);
    // it comes back and stops again
    lose_heartbeat();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 2);
}

// the state "companion lost" also ends at a disarm
TEST_F(CompanionControl, DisarmEndsTheLoss)
{
    lose_heartbeat();
    ASSERT_FALSE(vehicle.in_control());
    hal.util->set_soft_armed(false);
    advance_ms(50);
    hal.util->set_soft_armed(true);
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

TEST_F(CompanionControl, LinkLostEndsControl)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(100);
    vehicle.note_link_lost();
    // the event only sets a flag: the watchdog acts on it
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::LINK_LOST);
    // the loss action (hold) occurs one time
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    advance_ms(1000);
    EXPECT_EQ(vehicle.hold_calls, 1);

    // the link comes back: the next valid heartbeat gives the control back
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

TEST_F(CompanionControl, LinkLostWithoutControlDoesNothing)
{
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    vehicle.note_link_lost();
    advance_ms(200);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    // the old event does not act on a later control
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(CompanionControl, HeartbeatLossOutsideControlDoesNothing)
{
    config.loss_action = LossAction::RTL;
    reconfigure();

    // disarmed
    hal.util->set_soft_armed(false);
    advance_ms(6000);
    EXPECT_EQ(reason(), Reason::DISARMED);

    // armed in LOITER
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    hal.util->set_soft_armed(true);
    advance_ms(6000);
    EXPECT_FALSE(vehicle.in_control());

    // armed in AUTO with no segment
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    advance_ms(6000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.mode, MODE_AUTO);

    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_NE(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(CompanionControl, HeartbeatWithSameCounterDoesNotFeed)
{
    advance_with_heartbeat_ms(1000);
    // a heartbeat with a new counter counts
    vehicle.heartbeat(500);
    // the same message again and again
    for (uint16_t i = 0; i < 98; i++) {
        vehicle.heartbeat(500);
        advance_ms(50);
    }
    // the first one counted, 4.9 s before now
    EXPECT_TRUE(vehicle.in_control());
    for (uint16_t i = 0; i < 4; i++) {
        vehicle.heartbeat(500);
        advance_ms(50);
    }
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    // the same counter also does not end the state "companion lost"
    vehicle.heartbeat(500);
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
}

// Vortex: a wrong value of DDS_HB_TIMEOUT in flight does not switch the
// watchdog off. The default operates
TEST_F(CompanionControl, HeartbeatWatchdogIsNeverOff)
{
    int16_t holds = 0;
    for (const int16_t wrong : { 0, -1, INT16_MIN, 10001, 30000, INT16_MAX }) {
        // a good value that is not the default was there before
        config.heartbeat_timeout_ms = 9000;
        reconfigure();
        advance_with_heartbeat_ms(100);
        ASSERT_TRUE(vehicle.in_control()) << wrong;
        config.heartbeat_timeout_ms = wrong;
        reconfigure();
        advance_ms(5000);
        EXPECT_TRUE(vehicle.in_control()) << wrong;
        advance_ms(50);
        EXPECT_FALSE(vehicle.in_control()) << wrong;
        EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST) << wrong;
        EXPECT_EQ(vehicle.hold_calls, ++holds) << wrong;
    }
    // the largest good value operates
    config.heartbeat_timeout_ms = 10000;
    reconfigure();
    advance_with_heartbeat_ms(100);
    advance_ms(10000);
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
}

TEST_F(CompanionControl, HeartbeatKeepsControl)
{
    advance_with_heartbeat_ms(120000, 1000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_TRUE(vehicle.status().heartbeat_seen);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// ---------------------------------------------------------------------------
// the RC cut-off switch
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, CutoffEndsControlAndHoldsAStream)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);

    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::CUT_OFF);
    EXPECT_TRUE(vehicle.status().rc_cutoff);
    EXPECT_TRUE(vehicle.companion_locked_out());
    // the vehicle must not continue to fly the last velocity
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(CompanionControl, CutoffHoldsOnlyWhenTheVehicleFollowsTheCompanion)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(50);

    // nothing commanded: what the vehicle does in GUIDED is not the
    // command of the companion
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 0);
    switch_cutoff_off();
    ASSERT_TRUE(vehicle.in_control());

    // a go-to target
    ASSERT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), Result::ACCEPTED);
    advance_with_heartbeat_ms(2000);
    ASSERT_EQ(vehicle.hold_calls, 0);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 1);
    switch_cutoff_off();
    ASSERT_TRUE(vehicle.in_control());

    // the climb of a takeoff of the companion
    ASSERT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::ACCEPTED);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 2);
    switch_cutoff_off();
    ASSERT_TRUE(vehicle.in_control());

    // the setpoint watchdog held the vehicle already: no second hold
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(600);
    ASSERT_EQ(vehicle.hold_calls, 3);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 3);
    EXPECT_EQ(reason(), Reason::CUT_OFF);
}

// ---------------------------------------------------------------------------
// Vortex: control only while a fence limits the distance
// ---------------------------------------------------------------------------

using FenceRule = AP_ExternalControl_FenceRule;

class FenceControl : public CompanionControl
{
protected:
    void fence_off()
    {
        vehicle.fence.circle_on = false;
    }
    void fence_on()
    {
        vehicle.fence.circle_on = true;
    }
    // the fence is off, and the station arms the vehicle in GUIDED
    void arm_with_no_fence()
    {
        hal.util->set_soft_armed(false);
        fence_off();
        advance_ms(1000);
        ASSERT_EQ(reason(), Reason::DISARMED);
        hal.util->set_soft_armed(true);
    }
};

TEST_F(FenceControl, NoFenceGivesNoControl)
{
    arm_with_no_fence();
    advance_with_heartbeat_ms(100);
    EXPECT_TRUE(hal.util->get_soft_armed());
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::FENCE_OFF);

    expect_each_setpoint(Result::NOT_READY);
    expect_no_setpoint_reached_the_vehicle();
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NOT_READY);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.end_segment_calls, 0);
    // a bad value is INVALID also here
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(NAN, 0, 0), NAN), Result::INVALID);

    // nothing was commanded: no hold. One text for the full time
    advance_with_heartbeat_ms(20000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.fence_texts, 1);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);

    // a person switches the fence on: control at the next run
    fence_on();
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    expect_each_setpoint(Result::ACCEPTED);
    EXPECT_EQ(vehicle.fence_texts, 1);
}

// each fence that does not limit the distance
TEST_F(FenceControl, FenceThatIsNoLimitGivesNoControl)
{
    const struct {
        const char *what;
        FenceRule::Fence fence;
        bool control;
    } rows[] = {
        { "only a ceiling",             { true,  false, 300, false, true,  0 }, false },
        { "a circle with no radius",    { true,  true,  0,   false, true,  0 }, false },
        { "a circle that only reports", { false, true,  300, false, true,  0 }, false },
        { "only exclusion zones",       { true,  false, 300, true,  true,  0 }, false },
        { "a polygon that is off",      { true,  false, 300, false, true,  2 }, false },
        { "a polygon that did not load", { true, false, 300, true,  false, 2 }, false },
        { "an inclusion zone",          { true,  false, 300, true,  true,  1 }, true },
        { "a circle",                   { true,  true,  300, false, false, 0 }, true },
    };
    for (const auto &row : rows) {
        vehicle.fence = row.fence;
        // the state now, with no time of the filter. The Return around obstacles of Copter uses it
        EXPECT_EQ(vehicle.fence_limits_distance(), row.control) << row.what;
        advance_with_heartbeat_ms(700);
        EXPECT_EQ(vehicle.in_control(), row.control) << row.what;
        EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), row.control ? Result::ACCEPTED : Result::NOT_READY)
            << row.what;
    }
}

TEST_F(FenceControl, FenceOffEndsControlAndHoldsAPositionTarget)
{
    ASSERT_EQ(vehicle.companion_trajectory(position(100, 0, -10)), Result::ACCEPTED);
    advance_with_heartbeat_ms(2000);
    ASSERT_EQ(vehicle.hold_calls, 0);

    fence_off();
    advance_with_heartbeat_ms(600);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.fence_texts, 1);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.companion_trajectory(position(100, 0, -10)), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    advance_with_heartbeat_ms(5000);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.fence_texts, 1);

    // the fence is on again: control, and the old target does not start again
    fence_on();
    advance_with_heartbeat_ms(2000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.trajectory_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::NONE);
    EXPECT_EQ(vehicle.companion_trajectory(position(100, 0, -10)), Result::ACCEPTED);
}

TEST_F(FenceControl, FenceOffHoldsAStreamAndATakeoff)
{
    ASSERT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::ACCEPTED);
    fence_off();
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.hold_calls, 1);
    fence_on();
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.in_control());

    // the stream does not stop: the setpoint timeout gives no hold
    fence_off();
    for (uint8_t i = 0; i < 20; i++) {
        UNUSED_RESULT(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN));
        advance_with_heartbeat_ms(50);
    }
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 2);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
}

// the station flies in GUIDED. The fence rule does not stop its target
TEST_F(FenceControl, TargetOfTheStationStays)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.note_guided_target();
    fence_off();
    advance_with_heartbeat_ms(2000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// in GUIDED a person acts: the loss action does not end the hold
TEST_F(FenceControl, NoLossActionInGuided)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    ASSERT_EQ(vehicle.companion_trajectory(position(100, 0, -10)), Result::ACCEPTED);
    fence_off();
    advance_with_heartbeat_ms(60000);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
}

// with no companion the station gets no text and no action
TEST_F(FenceControl, NoCompanionNoText)
{
    fence_off();
    advance_ms(20000);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    EXPECT_EQ(vehicle.fence_texts, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    // a companion with no heartbeat asks: one text
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    EXPECT_EQ(vehicle.fence_texts, 1);
}

// a gap of less than 0.5 s, for example a change of FENCE_TYPE, does nothing.
// A fence that goes on and off again and again gives no fast change of control
TEST_F(FenceControl, ShortGapDoesNotEndControl)
{
    ASSERT_EQ(vehicle.companion_trajectory(position(100, 0, -10)), Result::ACCEPTED);
    const uint16_t before = changes();
    for (uint8_t i = 0; i < 20; i++) {
        fence_off();
        advance_with_heartbeat_ms(450);
        fence_on();
        advance_with_heartbeat_ms(50);
    }
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), before);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.fence_texts, 0);
    // positive control: the exact time. The first run with no fence starts it
    fence_off();
    advance_with_heartbeat_ms(500);
    EXPECT_TRUE(vehicle.in_control());
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
}

// the actions that lower the risk operate with no fence
TEST_F(FenceControl, SafetyActionsStayPermitted)
{
    arm_with_no_fence();
    advance_with_heartbeat_ms(100);
    ASSERT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    // the mode rule: a safety mode, and then each other safety mode. Not AUTO
    EXPECT_EQ(vehicle.companion_set_mode(MODE_AUTO), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
    // a hold needs GUIDED, as before
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
}

// the hold with no fence does not go around a different refusal
TEST_F(FenceControl, HoldNeedsEachOtherCondition)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    fence_off();
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(reason(), Reason::CUT_OFF);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::CUT_OFF);
    EXPECT_EQ(vehicle.fence_texts, 0);
    switch_cutoff_off();
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    EXPECT_EQ(vehicle.fence_texts, 1);

    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    hal.util->set_soft_armed(false);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// a mode change of a person has its own reason. A new choice of GUIDED with
// no fence is a new refusal, with one text
TEST_F(FenceControl, OtherReasonsComeFirst)
{
    fence_off();
    advance_with_heartbeat_ms(100);
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.fence_texts, 0);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    EXPECT_EQ(vehicle.fence_texts, 1);
}

// FENCE_AUTOENABLE 3: the arm switches the fence on, and the disarm off
TEST_F(FenceControl, FenceThatStartsAtTheArm)
{
    for (uint8_t i = 0; i < 3; i++) {
        fence_off();
        hal.util->set_soft_armed(false);
        advance_with_heartbeat_ms(1000);
        EXPECT_EQ(reason(), Reason::DISARMED);
        fence_on();
        hal.util->set_soft_armed(true);
        advance_with_heartbeat_ms(50);
        EXPECT_TRUE(vehicle.in_control());
        EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::ACCEPTED);
    }
    EXPECT_EQ(vehicle.fence_texts, 0);
}

// the fence rule is not the loss of the companion: no loss action, and a
// companion that comes back gets the reason of the fence
TEST_F(FenceControl, FenceOffAndCompanionLost)
{
    lose_heartbeat();
    ASSERT_EQ(reason(), Reason::HEARTBEAT_LOST);
    ASSERT_EQ(vehicle.hold_calls, 1);
    fence_off();
    advance_ms(1000);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(vehicle.fence_texts, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    EXPECT_EQ(vehicle.fence_texts, 1);
    advance_ms(10000);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(CompanionControl, CutoffWhileDisarmedDoesNotHold)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(50);
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    hal.util->set_soft_armed(false);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(reason(), Reason::DISARMED);
}

// a height that is no number is INVALID, with no floating point exception: SITL
// stops there
TEST_F(CompanionControl, TakeoffHeightThatIsNoNumber)
{
    for (const float height : { NAN, INFINITY, -INFINITY }) {
        feclearexcept(FE_INVALID);
        const Result result = vehicle.companion_command(Command::TAKEOFF, height);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << height;
        EXPECT_EQ(result, Result::INVALID) << height;
    }
    feclearexcept(FE_INVALID);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
}

TEST_F(CompanionControl, CutoffRefusesEachCompanionCommand)
{
    use_cutoff_channel();
    // no run of the watchdog: each command reads the switch itself
    vehicle.rc_pwm[6] = 1900;
    expect_each_setpoint(Result::CUT_OFF);
    for (const Command command : { Command::HOLD, Command::LAND, Command::RTL, Command::TAKEOFF, Command::END_SEGMENT }) {
        EXPECT_EQ(vehicle.companion_command(command, 10), Result::CUT_OFF) << "command " << unsigned(command);
    }
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::CUT_OFF);
    EXPECT_EQ(vehicle.companion_command_check(), Result::CUT_OFF);
    EXPECT_EQ(vehicle.companion_arm(false), Result::CUT_OFF);
    EXPECT_EQ(vehicle.companion_arm(true), Result::DENIED);

    // nothing reached the vehicle
    expect_no_setpoint_reached_the_vehicle();
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.end_segment_calls, 0);
    EXPECT_EQ(vehicle.arm_calls, 0);
    EXPECT_EQ(vehicle.disarm_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
}

TEST_F(CompanionControl, CutoffThreshold)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1699;
    advance_with_heartbeat_ms(100);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_FALSE(vehicle.status().rc_cutoff);

    vehicle.rc_pwm[6] = 1700;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::CUT_OFF);
    EXPECT_TRUE(vehicle.status().rc_cutoff);
}

// EC-24: the RC cut-off has hysteresis
TEST_F(CompanionControl, CutoffHysteresis)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(50);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(reason(), Reason::CUT_OFF);

    // between the two values the switch keeps its state: on
    vehicle.rc_pwm[6] = 1600;
    advance_with_heartbeat_ms(200);
    EXPECT_TRUE(vehicle.status().rc_cutoff);
    EXPECT_TRUE(vehicle.companion_locked_out());
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::CUT_OFF);

    // at the low value it goes off after 0.5 s. The mode is the authority:
    // the companion is in control again
    vehicle.rc_pwm[6] = 1500;
    advance_with_heartbeat_ms(500);
    EXPECT_TRUE(vehicle.status().rc_cutoff);
    EXPECT_FALSE(vehicle.in_control());
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.status().rc_cutoff);
    EXPECT_TRUE(vehicle.in_control());

    // between the two values the switch keeps its state: off
    vehicle.rc_pwm[6] = 1690;
    advance_with_heartbeat_ms(200);
    EXPECT_FALSE(vehicle.status().rc_cutoff);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

TEST_F(CompanionControl, CutoffKeepsItsStateWithoutRcInput)
{
    use_cutoff_channel();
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
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::CUT_OFF);

    // the pilot is back and the switch is low
    vehicle.rc_valid = true;
    advance_ms(500);
    EXPECT_TRUE(vehicle.companion_locked_out());
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_locked_out());
    EXPECT_TRUE(vehicle.in_control());
}

// a receiver that gives a low preset value for a short time at a loss of
// the transmitter, before it reports the loss
TEST_F(CompanionControl, ShortLowValuesDoNotEndTheCutoff)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    advance_ms(50);
    for (uint8_t i = 0; i < 5; i++) {
        vehicle.rc_pwm[6] = 1000;
        advance_ms(450);
        EXPECT_TRUE(vehicle.companion_locked_out());
        // the loss, then a value between low and high
        vehicle.rc_pwm[6] = i % 2 == 0 ? 0 : 1600;
        advance_ms(50);
        EXPECT_TRUE(vehicle.companion_locked_out());
    }
    // the channel of the switch is set to 0: no cut-off, at once
    config.rc_cutoff_channel = 0;
    reconfigure();
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_locked_out());
    EXPECT_TRUE(vehicle.in_control());
}

using CutoffInput = AP_ExternalControl::CutoffInput;
using CutoffFilter = AP_ExternalControl::CutoffFilter;

TEST(CutoffFilterTest, OnAtOnceOffAfterTheTime)
{
    CutoffFilter filter {};
    // the state at the boot is off. Low values and no values keep it
    EXPECT_FALSE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::NONE, 1000, 500));
    EXPECT_FALSE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 1001, 500));
    EXPECT_FALSE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::NONE, 1002, 500));
    // one high value
    EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::HIGH, 1003, 500));
    EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::NONE, 9000, 500));
    // the exact limit
    EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 10000, 500));
    EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 10499, 500));
    EXPECT_FALSE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 10500, 500));
    EXPECT_FALSE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::NONE, 10501, 500));
}

TEST(CutoffFilterTest, EachBreakStartsTheTimeAgain)
{
    for (const CutoffInput gap : { CutoffInput::NONE, CutoffInput::HIGH }) {
        CutoffFilter filter {};
        EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::HIGH, 0, 500));
        EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 100, 500));
        EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, gap, 599, 500));
        EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 600, 500));
        EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 1099, 500));
        EXPECT_FALSE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, 1100, 500));
    }
}

TEST(CutoffFilterTest, MillisecondCounterWrap)
{
    CutoffFilter filter {};
    const uint32_t start_ms = UINT32_MAX - 300;
    EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::HIGH, start_ms, 500));
    EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, start_ms, 500));
    for (uint32_t ms = 1; ms < 500; ms++) {
        EXPECT_TRUE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, start_ms + ms, 500)) << ms;
    }
    EXPECT_FALSE(AP_ExternalControl::cutoff_filter(filter, CutoffInput::LOW, start_ms + 500, 500));
}

TEST_F(CompanionControl, CutoffChannelZeroDisables)
{
    vehicle.rc_pwm[6] = 2000;
    advance_with_heartbeat_ms(200);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_FALSE(vehicle.status().rc_cutoff);
    EXPECT_FALSE(vehicle.companion_locked_out());
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

TEST_F(CompanionControl, NoRcInputIsNotACutoff)
{
    // a receiver that is not there gives zero. That must not lock out the companion
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 0;
    advance_with_heartbeat_ms(200);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_FALSE(vehicle.status().rc_cutoff);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

// Vortex F-19 (latch fault): the RC cut-off and a failure of the companion
// in the same cycle. The cut-off wins: no loss action
class CutoffInOneCycle : public CompanionControl
{
protected:
    void SetUp() override
    {
        CompanionControl::SetUp();
        config.rc_cutoff_channel = 7;
        config.loss_action = LossAction::RTL;
        reconfigure();
        vehicle.rc_pwm[6] = 1100;
        advance_with_heartbeat_ms(50);
        // A position target is not a stream: no setpoint watchdog. So each
        // hold in these tests is the hold of the cut-off
        ASSERT_EQ(vehicle.companion_trajectory(position(0, 0, -10)), Result::ACCEPTED);
        advance_with_heartbeat_ms(100);
    }

    // the cut-off, then one run of the watchdog
    void cutoff_and_update()
    {
        vehicle.rc_pwm[6] = 1900;
        advance_ms(50);
    }

    // the cut-off ended the control with its own hold and no loss action
    void expect_cutoff_won()
    {
        EXPECT_FALSE(vehicle.in_control());
        EXPECT_EQ(reason(), Reason::CUT_OFF);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        EXPECT_EQ(vehicle.land_calls, 0);
        EXPECT_EQ(vehicle.hold_calls, 1);
        EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    }
};

TEST_F(CutoffInOneCycle, HeartbeatLoss)
{
    // the last heartbeat came at the end of SetUp(). 5000 ms after it the
    // limit is not passed yet. It passes in the cycle of the cut-off
    advance_ms(5000);
    ASSERT_TRUE(vehicle.in_control());
    cutoff_and_update();
    expect_cutoff_won();

    // the switch goes off: control again. The companion comes back, and the
    // watchdog counts from its heartbeat
    switch_cutoff_off();
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(5000);
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(CutoffInOneCycle, LinkLoss)
{
    vehicle.note_link_lost();
    cutoff_and_update();
    expect_cutoff_won();
    // the event does not act on the next control
    switch_cutoff_off();
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

TEST_F(CutoffInOneCycle, CutoffAlone)
{
    cutoff_and_update();
    expect_cutoff_won();
}

// ---------------------------------------------------------------------------
// Vortex F-19 (S-90, S-105): the pre-arm check of the cut-off channel
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, PrearmNeedsTheCutoffChannel)
{
    char text[50] {};
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Companion cut-off not set (DDS_RC_CUT_CH)");

    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

// Vortex F-19 (pre-arm fault): the receiver must give the cut-off channel
TEST_F(CompanionControl, PrearmNeedsInputOnTheCutoffChannel)
{
    char text[50] {};
    use_cutoff_channel();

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

    // The vehicle has the channels 1 to 16. Input on a different one does not help
    vehicle.rc_pwm[15] = 1100;
    config.rc_cutoff_channel = 16;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
    for (const uint8_t channel : { 17, 18, 127 }) {
        config.rc_cutoff_channel = channel;
        reconfigure();
        text[0] = 0;
        EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text))) << int(channel);
        EXPECT_STREQ(text, "DDS_RC_CUT_CH is not a channel (1 to 16)");
        EXPECT_LT(strlen(text), 50U - strlen("PreArm: "));
    }

    // an airframe with no RC receiver by design has no cut-off input to check
    config.no_rc_by_design = true;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

TEST_F(CompanionControl, PrearmPassesWithNoRcByDesign)
{
    char text[50] {};
    config.no_rc_by_design = true;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

TEST_F(CompanionControl, PrearmPassesWhenCompanionIsOff)
{
    char text[50] {};
    config.companion_enabled = false;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

// Vortex: each time limit of the watchdog must have a good value at the arm
TEST_F(CompanionControl, PrearmNeedsTheTimeLimits)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    const int16_t setpoint_ms = config.setpoint_timeout_ms;
    const int16_t heartbeat_ms = config.heartbeat_timeout_ms;
    // an airframe with no RC receiver by design has a companion also
    for (const bool no_rc : {false, true}) {
        char text[50] {};
        config.no_rc_by_design = no_rc;
        for (const int16_t wrong : { 0, -1, INT16_MIN, 1001, INT16_MAX }) {
            config.setpoint_timeout_ms = wrong;
            reconfigure();
            EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text))) << wrong;
            EXPECT_STREQ(text, "DDS_SP_TIMEOUT is not 1 to 1000 ms");
            // the text with "PreArm: " goes into one STATUSTEXT
            EXPECT_LT(strlen(text), 50U - strlen("PreArm: "));
        }

        config.setpoint_timeout_ms = setpoint_ms;
        for (const int16_t wrong : { 0, -1, INT16_MIN, 10001, INT16_MAX }) {
            config.heartbeat_timeout_ms = wrong;
            reconfigure();
            EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text))) << wrong;
            EXPECT_STREQ(text, "DDS_HB_TIMEOUT is not 1 to 10000 ms");
            EXPECT_LT(strlen(text), 50U - strlen("PreArm: "));
        }

        // the smallest values and the largest values are good
        config.setpoint_timeout_ms = 1;
        config.heartbeat_timeout_ms = 1;
        reconfigure();
        EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
        config.setpoint_timeout_ms = 1000;
        config.heartbeat_timeout_ms = 10000;
        reconfigure();
        EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));

        config.setpoint_timeout_ms = setpoint_ms;
        config.heartbeat_timeout_ms = heartbeat_ms;
        reconfigure();
        EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
    }

    // an aircraft with no companion control has no check
    char text[50] {};
    config.companion_enabled = false;
    config.setpoint_timeout_ms = 0;
    config.heartbeat_timeout_ms = 0;
    reconfigure();
    EXPECT_TRUE(vehicle.prearm_check(text, sizeof(text)));
}

// Vortex F-19 (owner ruling S-101): DDS is not enabled or the DDS client did
// not start. The gripper stays open to the companion's MAVLink link. The
// cut-off stops each other right of this link
TEST_F(CompanionControl, OnlyTheGripperIsOpenWhenTheDdsClientDoesNotRun)
{
    config.companion_running = false;
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1900;
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_locked_out());

    config.companion_enabled = false;
    reconfigure();
    EXPECT_FALSE(vehicle.companion_locked_out());

    // on the ground only the cut-off refuses a safety mode and a mission
    hal.util->set_soft_armed(false);
    advance_ms(50);
    EXPECT_TRUE(vehicle.companion_cut_off());
    EXPECT_FALSE(vehicle.companion_mode_class_allowed(true));
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
    switch_cutoff_off();
    EXPECT_FALSE(vehicle.companion_cut_off());
    EXPECT_TRUE(vehicle.companion_mode_class_allowed(true));
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());

    // no channel: no cut-off
    vehicle.rc_pwm[6] = 1900;
    config.rc_cutoff_channel = 0;
    reconfigure();
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_cut_off());
    config.rc_cutoff_channel = 7;
    reconfigure();
    advance_ms(50);

    // the client runs: the cut-off locks out the companion
    config.companion_enabled = true;
    config.companion_running = true;
    reconfigure();
    EXPECT_TRUE(vehicle.companion_locked_out());
    switch_cutoff_off();
    EXPECT_FALSE(vehicle.companion_locked_out());
}

// ---------------------------------------------------------------------------
// the status
// ---------------------------------------------------------------------------

TEST_F(CompanionControl, StatusReportsAgesAndCounters)
{
    Status status = vehicle.status();
    EXPECT_EQ(status.setpoint_age_ms, UINT32_MAX);
    EXPECT_EQ(status.heartbeat_age_ms, UINT32_MAX);
    EXPECT_FALSE(status.heartbeat_seen);
    EXPECT_EQ(status.setpoint_type, Setpoint::NONE);

    beat();
    vehicle.note_setpoint(Setpoint::TRAJECTORY, true);
    advance_ms(250);
    status = vehicle.status();
    EXPECT_EQ(status.setpoint_age_ms, 250U);
    EXPECT_EQ(status.heartbeat_age_ms, 250U);
    EXPECT_TRUE(status.heartbeat_seen);
    EXPECT_EQ(status.setpoint_type, Setpoint::TRAJECTORY);
    EXPECT_EQ(status.last_result, Result::ACCEPTED);
    EXPECT_EQ(status.accepted_count, 1U);
    EXPECT_TRUE(status.in_control);
    EXPECT_EQ(status.mode, MODE_GUIDED);
    EXPECT_FALSE(status.segment);

    vehicle.note_rejected(Result::INVALID);
    vehicle.note_rejected(Result::NOT_READY);
    status = vehicle.status();
    EXPECT_EQ(status.rejected_count, 2U);
    EXPECT_EQ(status.last_result, Result::NOT_READY);
}

TEST_F(CompanionControl, ChangeCountFollowsEachChange)
{
    // the reason: a setpoint timeout
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    uint16_t before = changes();
    advance_with_heartbeat_ms(550);
    ASSERT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // the control, the mode and the reason
    before = changes();
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_EQ(changes(), uint16_t(before + 2));

    // the mode only
    before = changes();
    select_mode(MODE_RTL, ModeReason::RC_COMMAND);
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // the RC cut-off goes on, and off
    use_cutoff_channel();
    before = changes();
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(changes(), uint16_t(before + 1));
    before = changes();
    switch_cutoff_off();
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // the control and the mode
    before = changes();
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // the control and the mode, with the same reason as before
    before = changes();
    select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    ASSERT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // a segment starts: the control and the segment
    before = changes();
    vehicle.segment_active = true;
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // the segment ends: the control, the segment and the reason
    before = changes();
    vehicle.segment_active = false;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(reason(), Reason::SEGMENT_END);
    EXPECT_EQ(changes(), uint16_t(before + 2));

    // the companion is lost: the reason and the control. The next
    // heartbeat ends the state "companion lost", then the control starts
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    before = changes();
    lose_heartbeat();
    ASSERT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(changes(), uint16_t(before + 2));
    before = changes();
    beat();
    EXPECT_EQ(changes(), uint16_t(before + 1));
    advance_ms(50);
    ASSERT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 2));

    // no change: no count
    before = changes();
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(changes(), before);
}

TEST_F(CompanionControl, SurvivesMillisecondCounterWrap)
{
    // go to just before the 32 bit millisecond counter wraps (about 49.7
    // days). A heartbeat comes at that time
    now_us = (uint64_t(UINT32_MAX) - 300) * 1000ULL;
    vehicle.time_us = now_us;
    beat();
    vehicle.update();
    ASSERT_TRUE(vehicle.in_control());

    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    // the stream continues through the wrap
    for (uint8_t i = 0; i < 20; i++) {
        advance_with_heartbeat_ms(50);
        vehicle.note_setpoint(Setpoint::VELOCITY, true);
    }
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.status().setpoint_age_ms, 0U);
    EXPECT_EQ(vehicle.status().heartbeat_age_ms, 0U);

    // and the watchdogs still act after it
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    lose_heartbeat();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

// ---------------------------------------------------------------------------
// Vortex: the texts about a companion that is silent while the loss action does
// not guard it. test_silence.cpp has the rule. These tests have its inputs
// ---------------------------------------------------------------------------

class SilentCompanion : public CompanionControl
{
protected:
    // the pilot selects LOITER. The companion sends its last heartbeat then
    void silent_in_loiter()
    {
        select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        ASSERT_FALSE(vehicle.in_control());
    }

    void expect_no_action()
    {
        EXPECT_EQ(vehicle.hold_calls, 0);
        EXPECT_EQ(vehicle.land_calls, 0);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        EXPECT_EQ(vehicle.set_mode_calls, 0);
    }
};

TEST_F(SilentCompanion, OneWarningAndNoAction)
{
    silent_in_loiter();
    advance_ms(5000);
    EXPECT_EQ(vehicle.silent_texts, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.silent_texts, 1);
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 1);
    EXPECT_EQ(vehicle.back_texts, 0);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
    expect_no_action();

    // the heartbeat is back
    beat();
    advance_ms(50);
    EXPECT_EQ(vehicle.back_texts, 1);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.back_texts, 1);
    EXPECT_EQ(vehicle.silent_texts, 1);
    expect_no_action();
}

// no heartbeat since the boot. With DDS_ENABLE 0 none can come
TEST_F(SilentCompanion, NoHeartbeatSinceTheBoot)
{
    advance_ms(60000);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(60000);
    config.companion_enabled = false;
    config.companion_running = false;
    reconfigure();
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 0);
    EXPECT_EQ(vehicle.back_texts, 0);
}

// the warning comes after DDS_HB_TIMEOUT, for a value below and above the default
TEST_F(SilentCompanion, TimeLimitOfTheParameter)
{
    uint8_t texts = 0;
    for (const int16_t limit_ms : { 2000, 9000 }) {
        SCOPED_TRACE(limit_ms);
        config.heartbeat_timeout_ms = limit_ms;
        reconfigure();
        beat();
        silent_in_loiter();
        advance_ms(limit_ms);
        EXPECT_EQ(vehicle.silent_texts, texts);
        advance_ms(50);
        EXPECT_EQ(vehicle.silent_texts, ++texts);
        // the next row is not in the time between two texts
        advance_ms(60000);
    }
    expect_no_action();
}

// a wrong value of DDS_HB_TIMEOUT: the warning comes after the default
TEST_F(SilentCompanion, WrongTimeLimit)
{
    config.heartbeat_timeout_ms = 0;
    reconfigure();
    silent_in_loiter();
    advance_ms(5000);
    EXPECT_EQ(vehicle.silent_texts, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.silent_texts, 1);
}

// a planned stop on the ground gives no text. The station then arms in GUIDED:
// the companion has the control, but it did not show itself. The loss action
// does not guard such a companion, so the warning comes
TEST_F(SilentCompanion, WarningAtTheArm)
{
    hal.util->set_soft_armed(false);
    beat();
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 0);
    hal.util->set_soft_armed(true);
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.silent_texts, 1);
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 1);
    expect_no_action();
}

TEST_F(SilentCompanion, LossActionHasItsOwnText)
{
    lose_heartbeat();
    EXPECT_EQ(vehicle.hold_calls, 1);
    ASSERT_FALSE(vehicle.in_control());
    advance_ms(60000);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 0);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.back_texts, 0);
}

TEST_F(SilentCompanion, LinkLossHasItsOwnText)
{
    beat();
    vehicle.note_link_lost();
    advance_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 0);
}

// the time of the loss action starts with the control, after the last
// heartbeat. The warning does not come before the loss action
TEST_F(SilentCompanion, NoWarningBeforeTheLossAction)
{
    silent_in_loiter();
    advance_ms(3000);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(4950);
    ASSERT_TRUE(vehicle.in_control());
    ASSERT_GT(vehicle.status().heartbeat_age_ms, 5000U);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.silent_texts, 0);
    advance_ms(200);
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 0);
}

// a start of the control is no heartbeat
TEST_F(SilentCompanion, ControlDoesNotEndTheSilence)
{
    silent_in_loiter();
    advance_ms(5100);
    ASSERT_EQ(vehicle.silent_texts, 1);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(60000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.back_texts, 0);
    EXPECT_EQ(vehicle.silent_texts, 1);
    expect_no_action();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.back_texts, 1);
}

// in a segment the loss action guards also a companion that is silent already
TEST_F(SilentCompanion, SegmentInTheSilence)
{
    silent_in_loiter();
    advance_ms(5100);
    ASSERT_EQ(vehicle.silent_texts, 1);
    vehicle.segment_active = true;
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    advance_ms(5000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    advance_ms(100);
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(60000);
    EXPECT_EQ(vehicle.silent_texts, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// each time of the companion control goes through the wrap of the 32 bit
// millisecond counter: the clock starts 300 ms before it
class CounterWrap : public CompanionControl
{
protected:
    void SetUp() override
    {
        now_us = (uint64_t(UINT32_MAX) - 300) * 1000ULL;
        CompanionControl::SetUp();
        ASSERT_TRUE(vehicle.in_control());
    }
};

TEST_F(CounterWrap, Heartbeat)
{
    beat();
    advance_ms(5000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.status().heartbeat_age_ms, 5000U);
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(CounterWrap, Setpoint)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.status().setpoint_age_ms, 500U);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
}

TEST_F(CounterWrap, Lease)
{
    // an armed vehicle has no lock
    hal.util->set_soft_armed(false);
    vehicle.lock_value = 3;
    vehicle.update();
    advance_ms(2950);
    EXPECT_EQ(vehicle.lock_value, 1);
    EXPECT_TRUE(vehicle.update_lock_active());
    EXPECT_EQ(vehicle.lock_expired_texts, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.lock_value, 0);
    EXPECT_FALSE(vehicle.update_lock_active());
    EXPECT_EQ(vehicle.lock_expired_texts, 1);
}

TEST_F(CounterWrap, RequestText)
{
    EXPECT_TRUE(vehicle.request_control());
    EXPECT_FALSE(vehicle.request_control());
    advance_ms(9999);
    EXPECT_FALSE(vehicle.request_control());
    advance_ms(1);
    EXPECT_TRUE(vehicle.request_control());
    EXPECT_EQ(vehicle.request_texts, 2);
}

TEST_F(CounterWrap, Cutoff)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    advance_ms(50);
    ASSERT_TRUE(vehicle.companion_locked_out());
    // the first low value comes 200 ms before the wrap
    vehicle.rc_pwm[6] = 1100;
    advance_ms(500);
    EXPECT_TRUE(vehicle.companion_locked_out());
    advance_ms(50);
    EXPECT_FALSE(vehicle.companion_locked_out());
}

// ---------------------------------------------------------------------------
// the thread of the companion and the main thread
// ---------------------------------------------------------------------------

// The clock of the test vehicle is not for two threads: use a clock of the
// system. It is 60 times slower: a slow test computer must not trip a
// watchdog, and the shortest limit of 0.5 s is then 30 s
class ThreadVehicle : public FakeVehicle
{
protected:
    uint32_t now_ms() const override
    {
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        return uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(now).count() / 60);
    }
};

// One thread sends what the DDS thread sends with no scheduler semaphore:
// heartbeats, link losses, disarm requests, and the records of setpoints.
// The main thread runs update(). Each count and each result must agree
TEST(CompanionThreads, CountsAndStatesAgree)
{
    static constexpr uint32_t REQUESTS = 300;
    ThreadVehicle vehicle;
    const AP_ExternalControl::Config config {
        .setpoint_timeout_ms = 1000,
        .heartbeat_timeout_ms = 10000,
        .loss_action = LossAction::HOLD,
        .loss_wait_s = 0,
        .rc_cutoff_channel = 0,
        .companion_enabled = true,
        .companion_running = true,
        .no_rc_by_design = false,
        .alt_min_m = 2.0f,
    };
    vehicle.set_config(config);
    hal.util->set_soft_armed(true);
    vehicle.update();

    std::atomic<bool> done { false };
    // only the second thread writes these until the join
    uint32_t setpoints = 0;
    uint32_t refusals = 0;
    uint32_t losses = 0;
    uint32_t disarmed = 0;
    uint32_t queue_failures = 0;
    uint32_t wrong_status = 0;
    uint32_t counter = 0;

    std::thread companion([&] {
        for (uint32_t i = 0; i < REQUESTS; i++) {
            vehicle.heartbeat(++counter);
            vehicle.note_setpoint(Setpoint::VELOCITY, true);
            setpoints++;
            vehicle.note_rejected(Result::INVALID);
            refusals++;
            if (i % 3 == 0) {
                vehicle.note_link_lost();
                losses++;
            }

            // only this thread changes these numbers
            const Status s = vehicle.status();
            if (s.accepted_count != setpoints || s.rejected_count != refusals ||
                s.last_result != Result::INVALID || !s.heartbeat_seen ||
                s.setpoint_age_ms > 60000 || s.heartbeat_age_ms > 60000) {
                wrong_status++;
            }

            // one request at a time, and each one gets its result
            if (!vehicle.queue_arm_request(false) || vehicle.queue_arm_request(false)) {
                queue_failures++;
            }
            bool result = false;
            while (!vehicle.take_arm_result(result)) {
                std::this_thread::yield();
            }
            if (result) {
                disarmed++;
            }
        }
        done = true;
    });

    while (!done) {
        // the station arms again after each disarm
        hal.util->set_soft_armed(true);
        vehicle.update();
        std::this_thread::yield();
    }
    companion.join();

    EXPECT_EQ(wrong_status, 0U);
    EXPECT_EQ(queue_failures, 0U);
    EXPECT_EQ(disarmed, REQUESTS);
    EXPECT_EQ(vehicle.disarm_calls, REQUESTS);
    EXPECT_EQ(vehicle.arm_calls, 0);
    // a link loss gives at most one loss action, and nothing else holds
    EXPECT_LE(vehicle.hold_calls, losses);
    EXPECT_EQ(vehicle.status().accepted_count, setpoints);
    EXPECT_EQ(vehicle.status().rejected_count, refusals);

    // the end state: armed in GUIDED with a new heartbeat
    hal.util->set_soft_armed(true);
    vehicle.update();
    vehicle.heartbeat(++counter);
    vehicle.update();
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_TRUE(vehicle.status().in_control);
    hal.util->set_soft_armed(false);
}

// ---------------------------------------------------------------------------
// S-116, S-106: a companion segment of a mission
// ---------------------------------------------------------------------------

class MissionSegment : public CompanionControl
{
protected:
    // the station selects AUTO in flight, then the mission reaches its
    // companion segment
    void SetUp() override
    {
        CompanionControl::SetUp();
        select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
        ASSERT_FALSE(vehicle.in_control());
        vehicle.segment_active = true;
        advance_with_heartbeat_ms(50);
        ASSERT_TRUE(vehicle.in_control());
    }
};

TEST_F(MissionSegment, SetpointsAreAcceptedInTheSegment)
{
    EXPECT_TRUE(vehicle.status().segment);
    expect_each_setpoint(Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
}

// Vortex: with no fence there is no control in the segment. The mission keeps
// the item: there is no loss action
TEST_F(MissionSegment, NoFenceGivesNoControlInTheSegment)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(600);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_TRUE(vehicle.status().segment);
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    // one hold of the timeout or of the fence
    EXPECT_EQ(vehicle.hold_calls, 1);
    expect_each_setpoint(Result::NOT_READY);
    advance_ms(10000);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_FALSE(vehicle.companion_segment_refused());
    vehicle.fence.circle_on = true;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

// Vortex: the start of a segment with no fence. The vehicle skips the item
TEST_F(MissionSegment, SkippedWithNoFence)
{
    EXPECT_FALSE(vehicle.companion_segment_skipped());
    vehicle.fence.circle_on = false;
    // a gap of less than 0.5 s, for example a change of FENCE_TYPE
    advance_with_heartbeat_ms(450);
    EXPECT_FALSE(vehicle.companion_segment_skipped());
    advance_with_heartbeat_ms(150);
    EXPECT_TRUE(vehicle.companion_segment_skipped());
    EXPECT_EQ(vehicle.skip_texts, 1);

    // The item before the segment switches the fence on: no run of the
    // watchdog comes between
    vehicle.fence.circle_on = true;
    EXPECT_FALSE(vehicle.companion_segment_skipped());

    // with companion control off the segment does not change
    vehicle.fence.circle_on = false;
    advance_ms(600);
    config.companion_enabled = false;
    reconfigure();
    EXPECT_FALSE(vehicle.companion_segment_skipped());
    EXPECT_EQ(vehicle.skip_texts, 1);
}

// a DO_JUMP item can start the segment again and again: one text in 5 s
TEST_F(MissionSegment, SkipTextHasASpacing)
{
    vehicle.fence.circle_on = false;
    advance_ms(600);
    for (uint8_t i = 0; i < 101; i++) {
        EXPECT_TRUE(vehicle.companion_segment_skipped());
        advance_ms(50);
    }
    EXPECT_EQ(vehicle.skip_texts, 2);
}

// Vortex: the fence goes off in a segment with no time limit. The loss action
// ends the segment 5 s (the heartbeat limit) after the end of control, also
// if the companion sends its heartbeat
TEST_F(MissionSegment, NoFenceAndNoTimeLimitDoesTheLossAction)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(550);
    ASSERT_EQ(reason(), Reason::FENCE_OFF);
    advance_with_heartbeat_ms(5000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    // the return stays: the companion gets no control, and no second action
    vehicle.fence.circle_on = true;
    advance_with_heartbeat_ms(20000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
}

// also if the companion never came. LAND is the other action
TEST_F(MissionSegment, NoFenceAndNoCompanionLands)
{
    config.loss_action = LossAction::LAND;
    reconfigure();
    vehicle.fence.circle_on = false;
    advance_ms(5550);
    EXPECT_EQ(vehicle.land_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.land_calls, 1);
}

// each condition that keeps the hold
TEST_F(MissionSegment, NoFenceWithNoLossAction)
{
    const struct {
        const char *what;
        LossAction action;
        int16_t timeout_ms;
        bool time_limit;
        bool companion;
        uint16_t returns;
    } rows[] = {
        { "the action hold",                 LossAction::HOLD, 5000, false, true,  0 },
        { "the time limit of the segment",   LossAction::RTL,  5000, true,  true,  0 },
        { "companion control is off",        LossAction::RTL,  5000, false, false, 0 },
        // the limit 0 is wrong, so the default of 5 s operates
        { "positive control, the limit 0",   LossAction::RTL,  0,    false, true,  1 },
    };
    for (const auto &row : rows) {
        config.loss_action = row.action;
        config.heartbeat_timeout_ms = row.timeout_ms;
        config.companion_enabled = row.companion;
        reconfigure();
        vehicle.segment_limit_ms = row.time_limit ? 60000 : 0;
        vehicle.segment_id++;
        vehicle.fence.circle_on = true;
        advance_with_heartbeat_ms(50);
        ASSERT_TRUE(vehicle.in_control()) << row.what;
        vehicle.fence.circle_on = false;
        advance_with_heartbeat_ms(20000);
        EXPECT_EQ(vehicle.rtl_calls, row.returns) << row.what;
        EXPECT_FALSE(vehicle.in_control()) << row.what;
    }
    EXPECT_EQ(vehicle.land_calls, 0);
}

// the fence is on again before the end: the segment continues with control,
// and the next gap has its full time
TEST_F(MissionSegment, FenceOnAgainContinuesTheSegment)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    for (uint8_t i = 0; i < 3; i++) {
        vehicle.fence.circle_on = false;
        advance_with_heartbeat_ms(5500);
        EXPECT_FALSE(vehicle.in_control());
        vehicle.fence.circle_on = true;
        advance_with_heartbeat_ms(50);
        EXPECT_TRUE(vehicle.in_control());
    }
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
}

// a new segment item starts the time again
TEST_F(MissionSegment, NewSegmentStartsTheTimeWithNoFenceAgain)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(5000);
    vehicle.segment_id++;
    advance_with_heartbeat_ms(5050);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// no return and no landing is possible: one hold, and not one hold each cycle
TEST_F(MissionSegment, NoFenceAndNoActionPossibleHoldsOneTime)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.rtl_works = false;
    vehicle.land_works = false;
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(20000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(MissionSegment, SegmentEndGivesSegmentEnd)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    // the time limit, the end command or the next item ends the segment
    vehicle.segment_active = false;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::SEGMENT_END);
    EXPECT_FALSE(vehicle.status().segment);
    // the mission continues: no hold
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);

    // the next segment gives control again
    vehicle.segment_id++;
    vehicle.segment_active = true;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

// R2: a failsafe flies the mission. The companion has no control in its
// segment, and the vehicle ends the segment
TEST_F(MissionSegment, SegmentOfAFailsafeIsRefused)
{
    EXPECT_FALSE(vehicle.companion_segment_refused());
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);

    // a different reason in the same mode is not the end of the segment
    select_mode(MODE_AUTO, ModeReason::BATTERY_FAILSAFE);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_FALSE(vehicle.status().segment);
    EXPECT_EQ(reason(), Reason::FAILSAFE);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NOT_READY);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_TRUE(vehicle.companion_segment_refused());

    // no segment, or no companion control: the vehicle ends nothing
    vehicle.segment_active = false;
    EXPECT_FALSE(vehicle.companion_segment_refused());
    vehicle.segment_active = true;
    config.companion_enabled = false;
    reconfigure();
    EXPECT_FALSE(vehicle.companion_segment_refused());
    config.companion_enabled = true;
    reconfigure();

    // the RC cut-off alone does not end the segment
    select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.in_control());
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_FALSE(vehicle.companion_segment_refused());
}

// a failsafe that is active, in the mission of the pilot: only the landing
// sequence belongs to the failsafe
TEST_F(MissionSegment, SegmentInTheLandingOfAFailsafe)
{
    vehicle.failsafe = true;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_FALSE(vehicle.companion_segment_refused());

    vehicle.landing_sequence = true;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_TRUE(vehicle.companion_segment_refused());
    EXPECT_EQ(reason(), Reason::FAILSAFE);

    vehicle.failsafe = false;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(MissionSegment, NewSegmentRestartsTheWatchdog)
{
    // a stream in the first segment item
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(300);
    // the next item is again a segment: a new start of control
    vehicle.segment_id++;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::NONE);
    // the stream of the first item does not trip the setpoint watchdog
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_TRUE(vehicle.in_control());

    // the heartbeat watchdog also starts again at a new segment
    advance_ms(4000);
    vehicle.segment_id++;
    advance_ms(50);
    advance_ms(5000);
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(vehicle.hold_calls, 1);

    // the mission reaches the next segment: the companion stays lost. That
    // segment has one loss action, after its own time
    vehicle.segment_id++;
    advance_ms(5050);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 2);
    advance_ms(60000);
    EXPECT_EQ(vehicle.hold_calls, 2);

    // a person orders a segment: this ends the state "companion lost"
    vehicle.note_person();
    vehicle.segment_id++;
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

// Vortex: the companion is lost. Who gives it the control again?
TEST_F(MissionSegment, OnlyAPersonEndsTheLoss)
{
    const struct {
        const char *what;
        void (*act)(FakeVehicle &v);
        bool ends;
    } rows[] = {
        { "the same segment",             [](FakeVehicle &v) { }, false },
        { "a jump of the companion",      [](FakeVehicle &v) { v.segment_id++; }, false },
        { "a jump of the station",        [](FakeVehicle &v) { v.segment_id++; v.note_person(); }, true },
        { "an act with no new segment",   [](FakeVehicle &v) { v.note_person(); }, false },
        { "a segment with its target",    [](FakeVehicle &v) {
            // as Plane::do_nav_guided_enable()
            v.note_vehicle_target();
            v.segment_id++;
        }, false },
    };
    for (const auto &row : rows) {
        select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
        lose_heartbeat();
        ASSERT_EQ(reason(), Reason::HEARTBEAT_LOST) << row.what;
        advance_ms(1000);
        row.act(vehicle);
        advance_ms(50);
        EXPECT_EQ(vehicle.in_control(), row.ends) << row.what;
        // a lost companion cannot take the control with a setpoint
        EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), row.ends ? Result::ACCEPTED : Result::NOT_READY) << row.what;
        // its heartbeat gives the control back
        beat();
        advance_ms(50);
        EXPECT_TRUE(vehicle.in_control()) << row.what;
    }
}

// the station selects AUTO again, and the mission reaches the next segment
// some time later. This is a choice of a person from after the loss
TEST_F(MissionSegment, AutoOfThePersonBeforeTheSegment)
{
    lose_heartbeat();
    vehicle.segment_active = false;
    advance_ms(1000);
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_ms(1000);
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    advance_ms(1000);
    vehicle.segment_active = true;
    vehicle.segment_id++;
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

// an act from before the loss gives nothing after it
TEST_F(MissionSegment, ActBeforeTheLoss)
{
    vehicle.note_person();
    lose_heartbeat();
    vehicle.segment_id++;
    advance_ms(50);
    EXPECT_FALSE(vehicle.in_control());
}

// the loss action of a segment that starts with a lost companion
TEST_F(MissionSegment, NextSegmentOfALostCompanion)
{
    use_cutoff_channel();
    switch_cutoff_off();
    vehicle.rtl_works = false;
    vehicle.land_works = false;
    config.loss_action = LossAction::RTL;
    reconfigure();
    lose_heartbeat();
    ASSERT_EQ(vehicle.rtl_calls, 1);

    // the person cuts the companion off: no action. Then the switch is off
    vehicle.segment_id++;
    vehicle.rc_pwm[6] = 1900;
    advance_ms(20000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    vehicle.rc_pwm[6] = 1100;
    advance_ms(600);
    EXPECT_EQ(vehicle.rtl_calls, 2);

    // the segment ends before the time
    vehicle.segment_id++;
    advance_ms(3000);
    vehicle.segment_active = false;
    advance_ms(20000);
    EXPECT_EQ(vehicle.rtl_calls, 2);

    // the heartbeat comes before the time
    vehicle.segment_active = true;
    vehicle.segment_id++;
    advance_ms(3000);
    advance_with_heartbeat_ms(20000);
    EXPECT_EQ(vehicle.rtl_calls, 2);
    EXPECT_TRUE(vehicle.in_control());
}

// a wrong value of DDS_HB_TIMEOUT: a loss of the DDS link acts at once, and the
// next segment has the default time limit
TEST_F(MissionSegment, NextSegmentWithAWrongHeartbeatLimit)
{
    config.heartbeat_timeout_ms = 0;
    reconfigure();
    vehicle.note_link_lost();
    advance_ms(50);
    ASSERT_EQ(vehicle.hold_calls, 1);
    vehicle.segment_id++;
    advance_ms(5000);
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(100);
    EXPECT_EQ(vehicle.hold_calls, 2);
    advance_ms(60000);
    EXPECT_EQ(vehicle.hold_calls, 2);
    EXPECT_FALSE(vehicle.in_control());

    // with companion control off there is no loss action
    config.companion_enabled = false;
    reconfigure();
    vehicle.segment_id++;
    advance_ms(20000);
    EXPECT_EQ(vehicle.hold_calls, 2);
}

TEST_F(MissionSegment, PilotModeChangeInTheSegment)
{
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(MissionSegment, CompanionCommandsInTheSegment)
{
    // the companion can end its segment early (S-106). The command selects
    // no mode, and it is not a setpoint
    vehicle.is_landed = false;
    const uint32_t accepted = vehicle.status().accepted_count;
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::ACCEPTED);
    EXPECT_EQ(vehicle.end_segment_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.mode_reason, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.status().accepted_count, accepted);

    // the hold of the vehicle
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    EXPECT_EQ(vehicle.hold_calls, 1);

    // in flight the companion does not select GUIDED or AUTO
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_AUTO), Result::DENIED);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_TRUE(vehicle.in_control());

    // a safety mode leaves the mission
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::COMPANION_MODE_CHANGE);
}

TEST_F(MissionSegment, TakeoffIsNotReadyInASegment)
{
    vehicle.is_landed = true;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
}

// only the companion flies in a segment: the loss action also occurs when
// the companion never came. With companion control off, the station flies
// in the item (upstream) and there is no loss action
TEST_F(MissionSegment, NoCompanionInTheSegmentDoesTheLossAction)
{
    select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(6000);
    config.companion_enabled = false;
    config.companion_running = false;
    reconfigure();
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    advance_ms(60000);
    EXPECT_EQ(vehicle.hold_calls, 0);

    config.companion_enabled = true;
    config.companion_running = true;
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.segment_id++;
    advance_ms(50);
    advance_ms(5000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
}

TEST_F(MissionSegment, HeartbeatLossInTheSegmentDoesTheLossAction)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    lose_heartbeat();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (script item fault, S-116): in a NAV_SCRIPT_TIME item of a
// mission a Lua script flies the vehicle, not the companion
// ---------------------------------------------------------------------------

class MissionScriptItem : public CompanionControl
{
protected:
    void SetUp() override
    {
        CompanionControl::SetUp();
        vehicle.script_item = true;
        select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
        ASSERT_FALSE(vehicle.in_external_control_mode());
        ASSERT_FALSE(vehicle.in_control());
    }
};

TEST_F(MissionScriptItem, SetpointsAndFlightCommandsAreNotReady)
{
    expect_each_setpoint(Result::NOT_READY);
    for (const Command command : { Command::HOLD, Command::TAKEOFF, Command::END_SEGMENT }) {
        EXPECT_EQ(vehicle.companion_command(command, 10), Result::NOT_READY) << "command " << unsigned(command);
    }
    // the commands home, fence and servo
    EXPECT_EQ(vehicle.companion_command_check(), Result::NOT_READY);
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);

    // nothing reached the vehicle
    expect_no_setpoint_reached_the_vehicle();
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.end_segment_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
}

// the companion has no control in a script item: it selects no mode
TEST_F(MissionScriptItem, SafetyModesAreDenied)
{
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::DENIED);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
}

TEST_F(MissionScriptItem, NoLossActionInAScriptItem)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    advance_ms(6000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
}

// the rule applies only while the vehicle is armed. Disarmed, the script
// does not fly the vehicle
TEST_F(MissionScriptItem, RuleAppliesOnlyWhileArmed)
{
    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_command_check(), Result::ACCEPTED);
    hal.util->set_soft_armed(true);
    EXPECT_EQ(vehicle.companion_command_check(), Result::NOT_READY);
}

// ---------------------------------------------------------------------------
// Vortex: the wait before the return after a companion loss (DDS_LOSS_WAIT)
// ---------------------------------------------------------------------------

class LossWaitControl : public CompanionControl
{
protected:
    // the companion flies the vehicle in GUIDED. The model has a wait of 300 s
    void SetUp() override
    {
        CompanionControl::SetUp();
        vehicle.is_landed = false;
        config.loss_wait_s = 300;
        reconfigure();
        advance_with_heartbeat_ms(1000);
    }

    // the companion stops, and 50 ms of the wait are over
    void start_wait()
    {
        lose_heartbeat();
        ASSERT_EQ(reason(), Reason::HEARTBEAT_LOST);
        ASSERT_EQ(vehicle.hold_calls, 1);
        ASSERT_EQ(vehicle.rtl_calls, 0);
    }

    void expect_no_action_ms(uint32_t ms)
    {
        advance_ms(ms);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        EXPECT_EQ(vehicle.land_calls, 0);
    }
};

TEST_F(LossWaitControl, HoldsThenReturns)
{
    start_wait();
    expect_no_action_ms(299900);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_TRUE(vehicle.last_rtl_smart);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// the value 0: a hold with no end
TEST_F(LossWaitControl, OffHoldsWithNoEnd)
{
    config.loss_wait_s = 0;
    reconfigure();
    start_wait();
    expect_no_action_ms(1000000);
    // a new value starts no wait for an old loss
    config.loss_wait_s = 300;
    reconfigure();
    expect_no_action_ms(1000000);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
}

// the other loss actions do not wait
TEST_F(LossWaitControl, OnlyWithTheActionHold)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    lose_heartbeat();
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 0);

    config.loss_action = LossAction::LAND;
    reconfigure();
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(LossWaitControl, NoReturnPossible)
{
    vehicle.rtl_works = false;
    start_wait();
    advance_ms(300000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
}

// each act of a person ends the wait. An act of a different source does not
TEST_F(LossWaitControl, PersonInTheSameMode)
{
    const struct {
        const char *what;
        void (*act)(FakeVehicle &v);
        bool ends;
    } rows[] = {
        { "a target of the station", [](FakeVehicle &v) { v.note_guided_target(); }, true },
        { "a new speed of the station", [](FakeVehicle &v) { v.note_person(); }, true },
        { "a target of the vehicle itself", [](FakeVehicle &v) { v.note_vehicle_target(); }, false },
        { "GUIDED of the station", [](FakeVehicle &v) { v.note_same_mode(ModeReason::GCS_COMMAND); }, true },
        { "GUIDED of the pilot", [](FakeVehicle &v) { v.note_same_mode(ModeReason::RC_COMMAND); }, true },
        { "GUIDED of the companion", [](FakeVehicle &v) { v.note_same_mode(ModeReason::DDS_COMMAND); }, false },
        { "GUIDED of a failsafe", [](FakeVehicle &v) { v.note_same_mode(ModeReason::GCS_FAILSAFE); }, false },
    };
    for (const auto &row : rows) {
        select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        vehicle.rtl_calls = 0;
        lose_heartbeat();
        advance_ms(100000);
        row.act(vehicle);
        advance_ms(300000);
        EXPECT_EQ(vehicle.rtl_calls, row.ends ? 0 : 1) << row.what;
    }
}

// a target from before the loss does not end the wait
TEST_F(LossWaitControl, TargetBeforeTheLoss)
{
    vehicle.note_guided_target();
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    start_wait();
    advance_ms(300000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(LossWaitControl, StickOfThePilot)
{
    start_wait();
    // a pulse of 0.45 s
    vehicle.sticks = true;
    advance_ms(450);
    vehicle.sticks = false;
    advance_ms(299500);
    ASSERT_EQ(vehicle.rtl_calls, 1);

    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    vehicle.sticks = true;
    advance_ms(550);
    vehicle.sticks = false;
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// the pilot, the fence and a failsafe select a mode: it stays
TEST_F(LossWaitControl, NewModeEndsTheWait)
{
    const struct {
        uint8_t mode;
        ModeReason reason;
    } rows[] = {
        { MODE_LOITER, ModeReason::RC_COMMAND },
        { MODE_LOITER, ModeReason::GCS_COMMAND },
        { MODE_LOITER, ModeReason::FENCE_BREACHED },
        { MODE_RTL, ModeReason::GCS_FAILSAFE },
        { MODE_RTL, ModeReason::BATTERY_FAILSAFE },
        // the fence action of a Plane is GUIDED
        { MODE_GUIDED, ModeReason::FENCE_BREACHED },
    };
    for (const auto &row : rows) {
        select_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        lose_heartbeat();
        advance_ms(100000);
        vehicle.set_mode(row.mode, row.reason);
        expect_no_action_ms(600000);
        EXPECT_EQ(vehicle.mode, row.mode);
        EXPECT_EQ(vehicle.mode_reason, row.reason);
    }
}

TEST_F(LossWaitControl, DisarmAndLandingEndTheWait)
{
    start_wait();
    vehicle.is_landed = true;
    advance_ms(2050);
    vehicle.is_landed = false;
    expect_no_action_ms(600000);

    beat();
    advance_ms(5100);
    EXPECT_EQ(vehicle.hold_calls, 2);
    hal.util->set_soft_armed(false);
    advance_ms(50);
    hal.util->set_soft_armed(true);
    // with a new arm the companion is not lost, and it does not come
    expect_no_action_ms(100000);
}

// the heartbeat gives the control back, but the time continues
TEST_F(LossWaitControl, HeartbeatDoesNotStopTheTime)
{
    start_wait();
    advance_with_heartbeat_ms(299900);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// a companion that starts again and again
TEST_F(LossWaitControl, NewLossesDoNotStartTheTimeAgain)
{
    start_wait();
    for (uint8_t i = 0; i < 58; i++) {
        lose_heartbeat();
    }
    EXPECT_EQ(vehicle.hold_calls, 59);
    // 50 + 58 * 5100 ms are over
    beat();
    expect_no_action_ms(4100);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(LossWaitControl, AcceptedSetpointEndsTheWait)
{
    start_wait();
    // a lost companion has no control
    EXPECT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::NOT_READY);
    advance_ms(1000);
    // the vehicle refuses the target and stops
    beat();
    vehicle.setpoint_works = false;
    vehicle.hold_and_refuse = true;
    EXPECT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::DENIED);
    advance_with_heartbeat_ms(298950);
    ASSERT_EQ(vehicle.rtl_calls, 1);

    vehicle.setpoint_works = true;
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    advance_ms(100000);
    beat();
    EXPECT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::ACCEPTED);
    advance_with_heartbeat_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(LossWaitControl, AcceptedCommandEndsTheWait)
{
    start_wait();
    advance_ms(100000);
    beat();
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    advance_with_heartbeat_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    // the next loss has its full time
    lose_heartbeat();
    expect_no_action_ms(299900);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(LossWaitControl, LowBattery)
{
    using Battery = AP_ExternalControl_LossWait::Battery;
    start_wait();
    advance_ms(100000);
    vehicle.battery = Battery::RETURN;
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_FALSE(vehicle.last_rtl_smart);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);

    // the battery is low before the loss: no hold and no wait
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    EXPECT_EQ(vehicle.rtl_calls, 2);
    EXPECT_EQ(vehicle.hold_calls, 1);

    vehicle.battery = Battery::LAND;
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    EXPECT_EQ(vehicle.rtl_calls, 2);
    EXPECT_EQ(vehicle.land_calls, 1);
}

// a new value of the parameter applies to the wait that runs, from its start
TEST_F(LossWaitControl, NewValueInTheWait)
{
    start_wait();
    advance_ms(100000);
    config.loss_wait_s = 150;
    reconfigure();
    expect_no_action_ms(49900);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);

    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    config.loss_wait_s = 0;
    reconfigure();
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
}

// Plane finds the flight some time after the takeoff
TEST_F(LossWaitControl, LossBeforeTheVehicleShowsAFlight)
{
    vehicle.is_landed = true;
    start_wait();
    advance_ms(5000);
    vehicle.is_landed = false;
    expect_no_action_ms(294900);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(LossWaitControl, NoReturnFromTheGround)
{
    vehicle.is_landed = true;
    vehicle.battery = AP_ExternalControl_LossWait::Battery::RETURN;
    start_wait();
    expect_no_action_ms(600000);
}

class LossWaitSegment : public MissionSegment
{
protected:
    void SetUp() override
    {
        MissionSegment::SetUp();
        vehicle.is_landed = false;
        config.loss_wait_s = 300;
        reconfigure();
    }
};

TEST_F(LossWaitSegment, LossReturns)
{
    lose_heartbeat();
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(299900);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// The segment ends at its own limit and the mission continues. A companion
// that stays lost gives a new wait in the next segment
TEST_F(LossWaitSegment, NextSegmentHasItsOwnWait)
{
    lose_heartbeat();
    advance_ms(100000);
    vehicle.segment_active = false;
    advance_ms(400000);
    EXPECT_EQ(vehicle.rtl_calls, 0);

    vehicle.segment_active = true;
    vehicle.segment_id++;
    advance_ms(5100 + 100000);
    EXPECT_EQ(vehicle.hold_calls, 2);
    // the next item is a segment also: the same wait continues
    vehicle.segment_id++;
    advance_ms(199950);
    EXPECT_EQ(vehicle.hold_calls, 2);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// The lost companion selects its segment again and again, over a link that
// still operates. The time of the wait does not change
TEST_F(LossWaitSegment, JumpOfTheLostCompanion)
{
    lose_heartbeat();
    for (uint8_t i = 0; i < 29; i++) {
        advance_ms(10000);
        vehicle.segment_id++;
    }
    advance_ms(9900);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_FALSE(vehicle.in_control());
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// a jump of the station ends the wait. With no companion the loss action of
// the new segment starts a new wait
TEST_F(LossWaitSegment, JumpOfAPerson)
{
    lose_heartbeat();
    advance_ms(100000);
    vehicle.note_person();
    vehicle.segment_id++;
    advance_ms(5050);
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 2);
    advance_ms(299900);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(100);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// Plane continues the segment that runs: the jump of the station starts no new
// segment, but it is an act of a person
TEST_F(LossWaitSegment, JumpOfAPersonToTheSameSegment)
{
    lose_heartbeat();
    advance_ms(100000);
    vehicle.note_person();
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// the fence goes off in a segment with no time limit. The companion operates
TEST_F(LossWaitSegment, NoFence)
{
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(290000);
    EXPECT_FALSE(vehicle.in_control());
    // a hold of the companion is permitted with no fence. It is no reason to stay
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_with_heartbeat_ms(20000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// with no wait the vehicle holds already: there is no second hold
TEST_F(LossWaitSegment, NoFenceAndNoWait)
{
    config.loss_wait_s = 0;
    reconfigure();
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// a person starts the next segment and the DDS link stops between two runs
TEST_F(LossWaitSegment, LossAtTheStartOfTheNextSegment)
{
    lose_heartbeat();
    advance_ms(100000);
    vehicle.segment_id++;
    vehicle.note_person();
    vehicle.note_link_lost();
    advance_ms(50);
    ASSERT_EQ(vehicle.hold_calls, 2);
    advance_ms(299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(LossWaitSegment, FenceOnAgain)
{
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(100000);
    vehicle.fence.circle_on = true;
    advance_with_heartbeat_ms(600000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

// In a segment only the companion flies. The fence is on again, and the companion
// is silent: the loss of the companion starts its own wait
TEST_F(LossWaitSegment, FenceOnAgainWithNoCompanion)
{
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(100000);
    advance_ms(100000);
    vehicle.fence.circle_on = true;
    advance_ms(50 + 5050);
    EXPECT_EQ(reason(), Reason::HEARTBEAT_LOST);
    advance_ms(299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(LossWaitSegment, NoFenceWithATimeLimit)
{
    vehicle.segment_limit_ms = 60000;
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

// ---------------------------------------------------------------------------
// Vortex: the fence ends a flight of the companion in GUIDED (DDS_LOSS_WAIT)
// ---------------------------------------------------------------------------

class FenceEndsFlight : public LossWaitControl
{
protected:
    // the companion flies, and the control ends 500 ms after the fence went off.
    // The heartbeat continues. The wait starts in that run
    void fly_and_fence_off()
    {
        ASSERT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::ACCEPTED);
        advance_with_heartbeat_ms(1000);
        fence_off();
    }
    void fence_off()
    {
        vehicle.fence.circle_on = false;
        advance_with_heartbeat_ms(550);
        ASSERT_FALSE(vehicle.in_control());
        ASSERT_EQ(reason(), Reason::FENCE_OFF);
    }
    void expect_return_after_the_wait()
    {
        advance_with_heartbeat_ms(299950);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.rtl_calls, 1);
    }
    void expect_no_return()
    {
        advance_with_heartbeat_ms(600000);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        EXPECT_EQ(vehicle.land_calls, 0);
        EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    }
};

TEST_F(FenceEndsFlight, HoldsThenReturns)
{
    fly_and_fence_off();
    // the hold of the fence rule, and no second one
    EXPECT_EQ(vehicle.hold_calls, 1);
    expect_return_after_the_wait();
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
}

// the companion sent only its heartbeat: it is present and has the control
TEST_F(FenceEndsFlight, WithNoSetpoint)
{
    fence_off();
    expect_return_after_the_wait();
}

// a short gap, for example a change of FENCE_TYPE
TEST_F(FenceEndsFlight, ShortGap)
{
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(450);
    vehicle.fence.circle_on = true;
    expect_no_return();
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(FenceEndsFlight, WaitOff)
{
    config.loss_wait_s = 0;
    reconfigure();
    fly_and_fence_off();
    // a new value starts no wait for an old end of control
    config.loss_wait_s = 300;
    reconfigure();
    expect_no_return();
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// the wait is a part of the action hold. The other actions do not act in GUIDED
TEST_F(FenceEndsFlight, OtherLossAction)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    fly_and_fence_off();
    expect_no_return();
}

TEST_F(FenceEndsFlight, NoReturnFromTheGround)
{
    vehicle.is_landed = true;
    fly_and_fence_off();
    expect_no_return();
}

// the station gave the last target: the vehicle flies for a person
TEST_F(FenceEndsFlight, TargetOfTheStation)
{
    ASSERT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::ACCEPTED);
    vehicle.note_guided_target();
    // the control comes back, and the vehicle keeps the target of the station
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(1000);
    fence_off();
    EXPECT_EQ(vehicle.hold_calls, 0);
    expect_no_return();
}

// the companion takes the flight again with a setpoint
TEST_F(FenceEndsFlight, SetpointAfterTheTargetOfTheStation)
{
    vehicle.note_guided_target();
    // the control comes back, and the vehicle keeps the target of the station
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    fly_and_fence_off();
    expect_return_after_the_wait();
}

// a refused setpoint does not take the flight
TEST_F(FenceEndsFlight, RefusedSetpointAfterTheTargetOfTheStation)
{
    vehicle.note_guided_target();
    // the control comes back, and the vehicle keeps the target of the station
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    vehicle.setpoint_works = false;
    ASSERT_NE(vehicle.companion_trajectory(position(5, 0, -10)), Result::ACCEPTED);
    fence_off();
    expect_no_return();
}

// an airspeed is no target: the vehicle keeps the target of the station
TEST_F(FenceEndsFlight, AirspeedAfterTheTargetOfTheStation)
{
    vehicle.note_guided_target();
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_EQ(vehicle.companion_airspeed(20), Result::ACCEPTED);
    advance_with_heartbeat_ms(1000);
    fence_off();
    expect_no_return();
}

// a new selection of GUIDED gives the flight to the companion again
TEST_F(FenceEndsFlight, SelectionAfterTheTargetOfTheStation)
{
    vehicle.note_guided_target();
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(1000);
    fence_off();
    expect_return_after_the_wait();
}

// GUIDED again gives no target: the companion flies as before
TEST_F(FenceEndsFlight, GuidedAgainAfterTheLastSetpoint)
{
    ASSERT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::ACCEPTED);
    advance_with_heartbeat_ms(1000);
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    fence_off();
    expect_return_after_the_wait();
}

// GUIDED again does not take the flight from the station
TEST_F(FenceEndsFlight, GuidedAgainAfterTheTargetOfTheStation)
{
    vehicle.note_guided_target();
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(1000);
    fence_off();
    expect_no_return();
}

// the hold after the end of a stream is no act of a person
TEST_F(FenceEndsFlight, StreamThatStopped)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(1000);
    ASSERT_EQ(vehicle.hold_calls, 1);
    fence_off();
    expect_return_after_the_wait();
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// a stick in GUIDED does not take the flight from the companion
TEST_F(FenceEndsFlight, StickBeforeTheEnd)
{
    vehicle.sticks = true;
    advance_with_heartbeat_ms(1000);
    vehicle.sticks = false;
    fence_off();
    expect_return_after_the_wait();
}

// A command of the companion can see the end of the control before the watchdog
// does. The watchdog then acts only if the end is still there
class FenceEndSeenByACommand : public FenceEndsFlight
{
protected:
    void SetUp() override
    {
        FenceEndsFlight::SetUp();
        vehicle.fence.circle_on = false;
        advance_with_heartbeat_ms(500);
        ASSERT_TRUE(vehicle.in_control());
        now_us += 50 * 1000ULL;
        vehicle.time_us = now_us;
        ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
        ASSERT_FALSE(vehicle.in_control());
    }
};

TEST_F(FenceEndSeenByACommand, Returns)
{
    advance_with_heartbeat_ms(50);
    expect_return_after_the_wait();
}

TEST_F(FenceEndSeenByACommand, FenceOnBeforeTheWatchdog)
{
    vehicle.fence.circle_on = true;
    advance_with_heartbeat_ms(1000);
    EXPECT_TRUE(vehicle.in_control());
    vehicle.note_guided_target();
    // the control comes back, and the vehicle keeps the target of the station
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    fence_off();
    expect_no_return();
}

TEST_F(FenceEndSeenByACommand, NewModeBeforeTheWatchdog)
{
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    expect_no_return();
}

// the station flies in GUIDED, and no companion shows itself
TEST_F(FenceEndsFlight, NoCompanion)
{
    advance_ms(6000);
    select_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    advance_ms(6000);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(1000);
    ASSERT_TRUE(vehicle.in_control());
    vehicle.fence.circle_on = false;
    advance_ms(550);
    ASSERT_EQ(reason(), Reason::FENCE_OFF);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

// the station selects GUIDED again after the fence went off. This selection
// gives no control, and the companion did not fly after it
TEST_F(FenceEndsFlight, GuidedOfThePersonWithNoFence)
{
    fly_and_fence_off();
    advance_with_heartbeat_ms(1000);
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    expect_no_return();
}

TEST_F(FenceEndsFlight, PersonEndsTheWait)
{
    fly_and_fence_off();
    advance_with_heartbeat_ms(100000);
    vehicle.note_guided_target();
    expect_no_return();
}

// the fence is on again: the companion has the control as before
TEST_F(FenceEndsFlight, FenceOnAgain)
{
    fly_and_fence_off();
    advance_with_heartbeat_ms(100000);
    vehicle.fence.circle_on = true;
    expect_no_return();
    EXPECT_TRUE(vehicle.in_control());

    // the next end has its full time
    fence_off();
    expect_return_after_the_wait();
}

// The companion stopped in the wait. The fence is on again, but nobody flies
TEST_F(FenceEndsFlight, FenceOnAgainWithNoCompanion)
{
    fly_and_fence_off();
    advance_with_heartbeat_ms(100000);
    advance_ms(100000);
    vehicle.fence.circle_on = true;
    advance_ms(99950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// ---------------------------------------------------------------------------
// Vortex: the companion stops in the hold that it selected itself
// (DDS_LOSS_WAIT)
// ---------------------------------------------------------------------------

class OwnHold : public LossWaitControl
{
protected:
    void SetUp() override
    {
        LossWaitControl::SetUp();
        ASSERT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
        advance_with_heartbeat_ms(1000);
        ASSERT_FALSE(vehicle.in_control());
    }

    // 50 ms of the wait are over
    void stop_companion()
    {
        lose_heartbeat();
        ASSERT_EQ(vehicle.rtl_calls, 0);
    }

    void expect_no_return()
    {
        advance_ms(600000);
        EXPECT_EQ(vehicle.rtl_calls, 0);
        EXPECT_EQ(vehicle.land_calls, 0);
    }
};

TEST_F(OwnHold, HoldsThenReturns)
{
    stop_companion();
    // the mode holds the vehicle, and the text of the wait is the only one
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.silent_texts, 0);
    advance_ms(299900);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_TRUE(vehicle.last_rtl_smart);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.silent_texts, 0);
}

// a healthy companion keeps its right: it selects the return itself
TEST_F(OwnHold, HealthyCompanionSelectsTheReturn)
{
    advance_with_heartbeat_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.companion_set_mode(MODE_RTL), Result::ACCEPTED);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
}

// Its heartbeat over DDS stopped, but its link of MAVLink operates
TEST_F(OwnHold, SilentCompanionSelectsTheReturn)
{
    stop_companion();
    advance_ms(100000);
    ASSERT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));
    vehicle.set_mode(MODE_RTL, ModeReason::COMPANION_COMMAND);
    expect_no_return();
    EXPECT_EQ(vehicle.mode_reason, ModeReason::COMPANION_COMMAND);
}

// The heartbeat ends the wait, and it gives no control. The next silence has its
// own full wait
TEST_F(OwnHold, HeartbeatEndsTheWait)
{
    stop_companion();
    advance_ms(100000);
    advance_with_heartbeat_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.back_texts, 0);

    stop_companion();
    advance_ms(299900);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// The heartbeat has its full time from the start of the hold: the last heartbeat
// can be old then
TEST_F(OwnHold, TimeStartsWithTheHold)
{
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(1000);
    advance_ms(4000);
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    // 4 s and 5 s are over: the wait starts here
    advance_ms(50 + 5050);
    EXPECT_EQ(vehicle.silent_texts, 0);
    advance_ms(299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// with no wait the text about the silence comes 5 s after the last heartbeat
TEST_F(OwnHold, TimeOfTheTextWithNoWait)
{
    config.loss_wait_s = 0;
    reconfigure();
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(1000);
    advance_ms(4000);
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    advance_ms(1000);
    EXPECT_EQ(vehicle.silent_texts, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.silent_texts, 1);
}

// a new selection of the companion after the start of the silence
TEST_F(OwnHold, NewHoldHasItsOwnWait)
{
    stop_companion();
    advance_ms(100000);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    advance_ms(50 + 5050);
    advance_ms(299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(OwnHold, LowBattery)
{
    using Battery = AP_ExternalControl_LossWait::Battery;
    stop_companion();
    advance_ms(100000);
    vehicle.battery = Battery::RETURN;
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_FALSE(vehicle.last_rtl_smart);
}

TEST_F(OwnHold, CriticalBattery)
{
    stop_companion();
    vehicle.battery = AP_ExternalControl_LossWait::Battery::LAND;
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 1);
}

// no return and no landing is possible: the mode holds, with no new command
TEST_F(OwnHold, NoActionPossible)
{
    vehicle.rtl_works = false;
    vehicle.land_works = false;
    stop_companion();
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
}

// an act in the wait. Each row has a new vehicle
struct OwnHoldAct {
    const char *name;
    void (*act)(FakeVehicle &v);
    uint16_t returns;
};
static const OwnHoldAct own_hold_acts[] = {
    { "PositiveControl", [](FakeVehicle &v) { }, 1 },
    { "SameModeOfTheStation", [](FakeVehicle &v) {
        v.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
        v.note_same_mode(ModeReason::GCS_COMMAND);
    }, 0 },
    { "SameModeOfThePilot", [](FakeVehicle &v) {
        v.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
        v.note_same_mode(ModeReason::RC_COMMAND);
    }, 0 },
    { "SameModeOfAFailsafe", [](FakeVehicle &v) {
        v.set_mode(MODE_LOITER, ModeReason::GCS_FAILSAFE);
        v.note_same_mode(ModeReason::GCS_FAILSAFE);
    }, 0 },
    { "DifferentModeOfTheStation", [](FakeVehicle &v) { v.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND); }, 0 },
    { "ModeOfAFailsafe", [](FakeVehicle &v) { v.set_mode(MODE_LAND, ModeReason::BATTERY_FAILSAFE); }, 0 },
    { "JumpOfTheStation", [](FakeVehicle &v) { v.note_person(); }, 0 },
    { "StickOfThePilot", [](FakeVehicle &v) { v.sticks = true; }, 0 },
    { "Disarm", [](FakeVehicle &v) { hal.util->set_soft_armed(false); }, 0 },
    { "Landing", [](FakeVehicle &v) { v.is_landed = true; }, 0 },
};
class OwnHoldActs : public OwnHold, public ::testing::WithParamInterface<OwnHoldAct> {};

TEST_P(OwnHoldActs, InTheWait)
{
    stop_companion();
    advance_ms(100000);
    GetParam().act(vehicle);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, GetParam().returns);
    EXPECT_EQ(vehicle.land_calls, 0);
    // the silence had its text at the start of the wait
    EXPECT_EQ(vehicle.silent_texts, 0);
}
INSTANTIATE_TEST_CASE_P(AuthorityTests, OwnHoldActs, ::testing::ValuesIn(own_hold_acts),
                        [](const ::testing::TestParamInfo<OwnHoldAct> &row) { return std::string(row.param.name); });

// The state before the silence. Without a wait the station gets the text about
// the silence. Each row has a new vehicle
struct OwnHoldStart {
    const char *name;
    void (*change)(FakeVehicle &v, AP_ExternalControl::Config &config);
    uint16_t returns;
    uint16_t silent_texts;
};
static const OwnHoldStart own_hold_starts[] = {
    { "PositiveControl", [](FakeVehicle &v, AP_ExternalControl::Config &c) { }, 1, 0 },
    { "LoiterOfTheStation", [](FakeVehicle &v, AP_ExternalControl::Config &c) {
        v.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        v.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    }, 0, 1 },
    { "SameModeOfTheStation", [](FakeVehicle &v, AP_ExternalControl::Config &c) {
        v.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
        v.note_same_mode(ModeReason::GCS_COMMAND);
    }, 0, 1 },
    { "LandOfTheCompanion", [](FakeVehicle &v, AP_ExternalControl::Config &c) {
        v.set_mode(MODE_LAND, ModeReason::COMPANION_COMMAND);
    }, 0, 1 },
    { "JumpOfTheStation", [](FakeVehicle &v, AP_ExternalControl::Config &c) { v.note_person(); }, 0, 1 },
    { "OnTheGround", [](FakeVehicle &v, AP_ExternalControl::Config &c) { v.is_landed = true; }, 0, 1 },
    { "WaitOff", [](FakeVehicle &v, AP_ExternalControl::Config &c) { c.loss_wait_s = 0; }, 0, 1 },
    { "OtherLossAction", [](FakeVehicle &v, AP_ExternalControl::Config &c) { c.loss_action = LossAction::RTL; }, 0, 1 },
    { "CompanionControlOff", [](FakeVehicle &v, AP_ExternalControl::Config &c) { c.companion_enabled = false; }, 0, 1 },
    // the default time limit operates
    { "WrongHeartbeatLimit", [](FakeVehicle &v, AP_ExternalControl::Config &c) { c.heartbeat_timeout_ms = 0; }, 1, 0 },
    { "NewArm", [](FakeVehicle &v, AP_ExternalControl::Config &c) { v.disarm_and_arm(); }, 0, 1 },
};
class OwnHoldStarts : public OwnHold, public ::testing::WithParamInterface<OwnHoldStart> {};

TEST_P(OwnHoldStarts, BeforeTheSilence)
{
    GetParam().change(vehicle, config);
    reconfigure();
    stop_companion();
    EXPECT_EQ(vehicle.silent_texts, GetParam().silent_texts);
    // the state is the usual one again: no wait starts for the old silence
    config.loss_wait_s = 300;
    config.loss_action = LossAction::HOLD;
    config.companion_enabled = true;
    reconfigure();
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, GetParam().returns);
    EXPECT_EQ(vehicle.silent_texts, GetParam().silent_texts);
    EXPECT_EQ(vehicle.land_calls, 0);
}
INSTANTIATE_TEST_CASE_P(AuthorityTests, OwnHoldStarts, ::testing::ValuesIn(own_hold_starts),
                        [](const ::testing::TestParamInfo<OwnHoldStart> &row) { return std::string(row.param.name); });

// the pilot flies in the LOITER of the companion before the silence
TEST_F(OwnHold, StickBeforeTheSilence)
{
    vehicle.sticks = true;
    advance_with_heartbeat_ms(550);
    vehicle.sticks = false;
    stop_companion();
    EXPECT_EQ(vehicle.silent_texts, 1);
    expect_no_return();
}

TEST_F(OwnHold, StickPulseBeforeTheSilence)
{
    for (uint8_t i = 0; i < 3; i++) {
        vehicle.sticks = true;
        advance_with_heartbeat_ms(450);
        vehicle.sticks = false;
        advance_with_heartbeat_ms(50);
    }
    stop_companion();
    advance_ms(300000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// The RC cut-off is an act of a person, also if the switch is off again
TEST_F(OwnHold, CutOffBeforeTheSilence)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(100);
    switch_cutoff_off();
    stop_companion();
    expect_no_return();
}

// a companion that never sent a heartbeat cannot stop it
TEST_F(CompanionControl, OwnHoldWithNoHeartbeat)
{
    vehicle.is_landed = false;
    config.loss_wait_s = 300;
    reconfigure();
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.silent_texts, 0);
}

// the vehicle finds its flight after the start of the silence
TEST_F(OwnHold, FlightAfterTheSilence)
{
    vehicle.is_landed = true;
    stop_companion();
    advance_ms(1000);
    vehicle.is_landed = false;
    advance_ms(50 + 299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// ---------------------------------------------------------------------------
// Vortex: a lost position stops the wait. When it is good again, the vehicle
// holds in BRAKE or LOITER, and the wait starts again (AP_Vehicle_WaitAgain)
// ---------------------------------------------------------------------------

static constexpr uint8_t MODE_ALT_HOLD = 2;

static void lose_position(FakeVehicle &vehicle)
{
    ASSERT_TRUE(vehicle.loss_wait_active());
    vehicle.set_mode(MODE_ALT_HOLD, ModeReason::EKF_FAILSAFE);
    // also before the next run
    ASSERT_FALSE(vehicle.loss_wait_active());
}

static void find_position(FakeVehicle &vehicle)
{
    ASSERT_TRUE(vehicle.loss_wait_on());
    vehicle.set_mode(MODE_LOITER, ModeReason::FAILSAFE);
    ASSERT_EQ(300, vehicle.start_loss_wait_again());
}

TEST_F(LossWaitControl, AgainAfterALostPosition)
{
    EXPECT_FALSE(vehicle.loss_wait_active());
    EXPECT_TRUE(vehicle.loss_wait_on());
    start_wait();
    advance_ms(200000);
    // two times
    for (uint8_t i = 0; i < 2; i++) {
        lose_position(vehicle);
        expect_no_action_ms(1000000);
        find_position(vehicle);
        EXPECT_TRUE(vehicle.loss_wait_on());
        expect_no_action_ms(250000);
    }
    // the full time after the second one
    expect_no_action_ms(49950);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_TRUE(vehicle.last_rtl_smart);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
    EXPECT_FALSE(vehicle.loss_wait_active());
    // the mode holds the vehicle: no second hold
    EXPECT_EQ(vehicle.hold_calls, 1);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// The mode has a safety reason. The companion cannot fly or select a mode in it, so its heartbeat does not end the wait
TEST_F(LossWaitControl, AgainWithACompanionThatIsBack)
{
    start_wait();
    lose_position(vehicle);
    advance_with_heartbeat_ms(10000);
    EXPECT_NE(vehicle.companion_set_mode(MODE_RTL), Result::ACCEPTED);
    find_position(vehicle);
    advance_with_heartbeat_ms(150000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_NE(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    EXPECT_NE(vehicle.companion_set_mode(MODE_GUIDED), Result::ACCEPTED);
    EXPECT_NE(vehicle.companion_trajectory(position(5, 0, -10)), Result::ACCEPTED);
    advance_with_heartbeat_ms(149950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(OwnHold, AgainAfterALostPosition)
{
    stop_companion();
    lose_position(vehicle);
    advance_ms(10000);
    find_position(vehicle);
    // the heartbeat is back in this wait
    advance_with_heartbeat_ms(299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(FenceEndsFlight, AgainAfterALostPosition)
{
    fly_and_fence_off();
    lose_position(vehicle);
    advance_with_heartbeat_ms(10000);
    find_position(vehicle);
    advance_with_heartbeat_ms(100000);
    // the companion does not get the control back in this mode
    vehicle.fence.circle_on = true;
    advance_with_heartbeat_ms(199950);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// a segment has its number, and the hold has none
TEST_F(LossWaitSegment, AgainAfterALostPosition)
{
    lose_heartbeat();
    lose_position(vehicle);
    vehicle.segment_active = false;
    advance_ms(10000);
    find_position(vehicle);
    advance_ms(299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// the vehicle changes its mode two times between two runs of the watchdog
TEST_F(LossWaitSegment, AgainBeforeTheNextRun)
{
    lose_heartbeat();
    advance_ms(200000);
    lose_position(vehicle);
    vehicle.segment_active = false;
    find_position(vehicle);
    advance_ms(299950);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

// A person acted in the wait before the position was lost
TEST_F(LossWaitControl, NotAgainAfterAPerson)
{
    start_wait();
    ASSERT_TRUE(vehicle.loss_wait_active());
    // a target of the station. The control has the reason 12 after it
    vehicle.note_guided_target();
    EXPECT_FALSE(vehicle.loss_wait_active());
    advance_ms(100);
    EXPECT_FALSE(vehicle.loss_wait_active());

    select_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    ASSERT_TRUE(vehicle.loss_wait_active());
    vehicle.note_person();
    EXPECT_FALSE(vehicle.loss_wait_active());
}

TEST_F(LossWaitControl, AgainWithALowBattery)
{
    start_wait();
    lose_position(vehicle);
    advance_ms(1000);
    vehicle.battery = AP_ExternalControl_LossWait::Battery::RETURN;
    vehicle.set_mode(MODE_LOITER, ModeReason::FAILSAFE);
    // the return comes in the next run, and the wait has no text
    EXPECT_EQ(0, vehicle.start_loss_wait_again());
    EXPECT_EQ(vehicle.rtl_calls, 0);
    advance_ms(50);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_FALSE(vehicle.last_rtl_smart);
}

TEST_F(LossWaitControl, AgainWithNoWait)
{
    start_wait();
    lose_position(vehicle);
    config.loss_wait_s = 0;
    reconfigure();
    EXPECT_FALSE(vehicle.loss_wait_on());
    vehicle.set_mode(MODE_LOITER, ModeReason::FAILSAFE);
    EXPECT_EQ(0, vehicle.start_loss_wait_again());
    config.loss_wait_s = 300;
    config.loss_action = LossAction::LAND;
    reconfigure();
    EXPECT_FALSE(vehicle.loss_wait_on());
    config.loss_action = LossAction::HOLD;
    reconfigure();
    expect_no_action_ms(600000);
}

// no return and no landing is possible: the mode holds the vehicle
TEST_F(LossWaitControl, AgainWithNoReturn)
{
    start_wait();
    lose_position(vehicle);
    find_position(vehicle);
    vehicle.rtl_works = false;
    vehicle.land_works = false;
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_LOITER);
}

// The position is lost on the return after the wait: the return starts again with no new wait
TEST_F(LossWaitControl, ReturnAgainAfterALostPosition)
{
    EXPECT_FALSE(vehicle.loss_wait_returns());
    start_wait();
    EXPECT_FALSE(vehicle.loss_wait_returns());
    advance_ms(299950);
    ASSERT_EQ(vehicle.rtl_calls, 1);
    // two times
    for (uint8_t i = 0; i < 2; i++) {
        EXPECT_TRUE(vehicle.loss_wait_returns());
        advance_ms(10000);
        EXPECT_TRUE(vehicle.loss_wait_returns());
        vehicle.set_mode(MODE_ALT_HOLD, ModeReason::EKF_FAILSAFE);
        EXPECT_FALSE(vehicle.loss_wait_returns());
        EXPECT_FALSE(vehicle.loss_wait_active());
        advance_ms(10000);
        vehicle.start_loss_return_again();
        EXPECT_EQ(vehicle.rtl_calls, 2 + i);
        EXPECT_TRUE(vehicle.last_rtl_smart);
        EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
        EXPECT_EQ(vehicle.mode, MODE_RTL);
    }
    // a low battery: the straight line
    vehicle.battery = AP_ExternalControl_LossWait::Battery::RETURN;
    vehicle.set_mode(MODE_ALT_HOLD, ModeReason::EKF_FAILSAFE);
    vehicle.start_loss_return_again();
    EXPECT_EQ(vehicle.rtl_calls, 4);
    EXPECT_FALSE(vehicle.last_rtl_smart);
    EXPECT_TRUE(vehicle.loss_wait_returns());
    // the battery demanded a landing
    vehicle.battery = AP_ExternalControl_LossWait::Battery::LAND;
    vehicle.set_mode(MODE_ALT_HOLD, ModeReason::EKF_FAILSAFE);
    vehicle.start_loss_return_again();
    EXPECT_EQ(vehicle.rtl_calls, 4);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_FALSE(vehicle.loss_wait_returns());
}

TEST_F(LossWaitControl, ReturnOfABatteryInTheWait)
{
    start_wait();
    vehicle.battery = AP_ExternalControl_LossWait::Battery::RETURN;
    advance_ms(50);
    ASSERT_EQ(vehicle.rtl_calls, 1);
    EXPECT_TRUE(vehicle.loss_wait_returns());
}

// a different source has the return now
TEST_F(LossWaitControl, ReturnOfADifferentSource)
{
    for (const ModeReason reason_now : { ModeReason::GCS_COMMAND, ModeReason::RC_COMMAND, ModeReason::BATTERY_FAILSAFE }) {
        for (const bool new_mode : { false, true }) {
            vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
            select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
            lose_heartbeat();
            advance_ms(300000);
            ASSERT_TRUE(vehicle.loss_wait_returns());
            if (new_mode) {
                vehicle.set_mode(MODE_LOITER, reason_now);
            }
            vehicle.set_mode(MODE_RTL, reason_now);
            EXPECT_FALSE(vehicle.loss_wait_returns());
        }
    }
    // also a new mode with the same reason
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_RTL, ModeReason::FAILSAFE);
    EXPECT_FALSE(vehicle.loss_wait_returns());
}

// a loss action with no wait, and a new flight
TEST_F(LossWaitControl, ReturnWithNoWait)
{
    start_wait();
    advance_ms(299950);
    ASSERT_TRUE(vehicle.loss_wait_returns());
    vehicle.disarm_and_arm();
    advance_ms(50);
    EXPECT_FALSE(vehicle.loss_wait_returns());

    config.loss_action = LossAction::RTL;
    reconfigure();
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    lose_heartbeat();
    ASSERT_EQ(vehicle.mode, MODE_RTL);
    ASSERT_EQ(vehicle.mode_reason, ModeReason::FAILSAFE);
    EXPECT_FALSE(vehicle.loss_wait_returns());
}

// an act in the wait that started again: the same table as for the own hold
class AgainActs : public OwnHold, public ::testing::WithParamInterface<OwnHoldAct> {};

TEST_P(AgainActs, InTheWait)
{
    stop_companion();
    lose_position(vehicle);
    advance_ms(1000);
    find_position(vehicle);
    advance_ms(100000);
    GetParam().act(vehicle);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, GetParam().returns);
    EXPECT_EQ(vehicle.land_calls, 0);
}
INSTANTIATE_TEST_CASE_P(AuthorityTests, AgainActs, ::testing::ValuesIn(own_hold_acts),
                        [](const ::testing::TestParamInfo<OwnHoldAct> &row) { return std::string(row.param.name); });

// a new loss of the companion has the usual rule: its heartbeat ends the wait in its own hold
TEST_F(OwnHold, TheUsualRuleAfterIt)
{
    stop_companion();
    lose_position(vehicle);
    find_position(vehicle);
    advance_ms(1000);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_EQ(vehicle.companion_set_mode(MODE_LOITER), Result::ACCEPTED);
    advance_with_heartbeat_ms(1000);
    stop_companion();
    ASSERT_TRUE(vehicle.loss_wait_active());
    advance_with_heartbeat_ms(100);
    EXPECT_FALSE(vehicle.loss_wait_active());
    advance_with_heartbeat_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

// ---------------------------------------------------------------------------
// Vortex: two changes of the mode, or of the arm state, between two runs of
// the watchdog. The present state is then the same as before
// ---------------------------------------------------------------------------

// the station selects a different mode and then GUIDED, with no run between
static void fast_entry(FakeVehicle &vehicle, ModeReason reason = ModeReason::GCS_COMMAND)
{
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_GUIDED, reason);
}

TEST_F(CompanionControl, FastEntryEndsTheLoss)
{
    lose_heartbeat();
    ASSERT_FALSE(vehicle.in_control());
    // GUIDED again is not an entry
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(1000);
    ASSERT_FALSE(vehicle.in_control());
    fast_entry(vehicle);
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    // the companion did not come back: no second loss action
    advance_ms(30000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// the second selection is of the fence: the companion gets no control
TEST_F(CompanionControl, FastEntryOfASafetyReason)
{
    advance_with_heartbeat_ms(1000);
    fast_entry(vehicle, ModeReason::FENCE_BREACHED);
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::FAILSAFE);
}

TEST_F(CompanionControl, FastEntryIsReported)
{
    advance_with_heartbeat_ms(1000);
    ASSERT_NE(reason(), Reason::PILOT_MODE_CHANGE);
    const uint16_t before = changes();
    fast_entry(vehicle);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_NE(changes(), before);
}

// A client with no heartbeat flew before. The station then flies in GUIDED:
// no loss action and no hold of an old stream stops its flight
TEST_F(CompanionControl, FastEntryStartsTheWatchdogsAgain)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    advance_ms(1000);
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_ms(100);
    fast_entry(vehicle);
    advance_ms(30000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(FenceControl, FastEntryGivesTheTextAgain)
{
    vehicle.fence.circle_on = false;
    advance_with_heartbeat_ms(2000);
    ASSERT_EQ(vehicle.fence_texts, 1);
    fast_entry(vehicle);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.fence_texts, 2);
}

// from a segment directly into GUIDED: the companion can fly in the two
TEST_F(MissionSegment, GuidedAfterTheSegmentEndsTheLoss)
{
    lose_heartbeat();
    ASSERT_FALSE(vehicle.in_control());
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

TEST_F(LossWaitControl, FastEntryEndsTheWait)
{
    start_wait();
    advance_ms(100000);
    fast_entry(vehicle);
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
}

TEST_F(LossWaitControl, FastArmEndsTheLossAndTheWait)
{
    start_wait();
    vehicle.disarm_and_arm();
    advance_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    advance_ms(600000);
    EXPECT_EQ(vehicle.rtl_calls, 0);
}

TEST_F(CompanionControl, FastArmIsReported)
{
    advance_with_heartbeat_ms(1000);
    ASSERT_NE(reason(), Reason::DISARMED);
    vehicle.disarm_and_arm();
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::DISARMED);
}

// A mode from before the arm belongs to the person who armed, also if the
// watchdog did not see the disarm
TEST_F(CompanionControl, FastArmTakesTheSafetyModeOfTheCompanion)
{
    advance_with_heartbeat_ms(1000);
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));
    vehicle.disarm_and_arm();
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.companion_mode_allowed(MODE_RTL));

    // the station selects GUIDED, and the companion selects the mode again
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    vehicle.set_mode(MODE_LOITER, ModeReason::COMPANION_COMMAND);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_RTL));
}

// ---------------------------------------------------------------------------
// Vortex (owner ruling of 2026-12-25): the operator wins. A guided target of
// the station or of a script ends the control of the companion
// ---------------------------------------------------------------------------

// The control ends at once, with one change. The companion flies nothing and
// selects no mode: a person flies
TEST_F(CompanionControl, TargetOfTheOperatorEndsTheControl)
{
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(100);
    uint16_t before = changes();
    EXPECT_FALSE(vehicle.note_guided_target());
    Status s = vehicle.status();
    EXPECT_FALSE(s.in_control);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(s.reason, Reason::OTHER_TARGET);
    EXPECT_EQ(s.change_count, uint16_t(before + 1));
    EXPECT_EQ(s.mode, MODE_GUIDED);

    // more targets, and the time, change nothing
    for (uint8_t i = 0; i < 10; i++) {
        vehicle.note_guided_target();
        advance_with_heartbeat_ms(500);
    }
    EXPECT_EQ(changes(), uint16_t(before + 1));
    EXPECT_EQ(vehicle.hold_calls, 0);

    // nothing of the companion reaches the vehicle
    vehicle.velocity_calls = 0;
    expect_each_setpoint(Result::NOT_READY);
    expect_no_setpoint_reached_the_vehicle();
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::DENIED);
    EXPECT_FALSE(vehicle.companion_mode_class_allowed(true));
    for (const uint8_t mode : { MODE_LOITER, MODE_RTL, MODE_LAND }) {
        EXPECT_FALSE(vehicle.companion_mode_allowed(mode));
        EXPECT_EQ(vehicle.companion_set_mode(mode), Result::DENIED);
    }
    EXPECT_EQ(vehicle.companion_set_mode(MODE_GUIDED), Result::DENIED);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(changes(), uint16_t(before + 1));
}

// GUIDED of a person gives the control back, also when GUIDED is the present
// mode. The stream of before is forgotten. GUIDED of a different source does not
TEST_F(CompanionControl, OnlyAPersonGivesTheControlBack)
{
    for (const ModeReason other : { ModeReason::DDS_COMMAND, ModeReason::COMPANION_COMMAND, ModeReason::SCRIPTING,
                                    ModeReason::GCS_FAILSAFE, ModeReason::AVOIDANCE_RECOVERY }) {
        ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
        vehicle.note_guided_target();
        vehicle.note_same_mode(other);
        advance_with_heartbeat_ms(100);
        EXPECT_FALSE(vehicle.in_control()) << "reason " << unsigned(other);
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        ASSERT_TRUE(vehicle.in_control());
    }
    for (const ModeReason person : { ModeReason::GCS_COMMAND, ModeReason::RC_COMMAND, ModeReason::AUX_FUNCTION }) {
        ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
        vehicle.note_guided_target();
        const uint16_t before = changes();
        vehicle.note_same_mode(person);
        advance_with_heartbeat_ms(50);
        EXPECT_TRUE(vehicle.in_control()) << "reason " << unsigned(person);
        EXPECT_EQ(changes(), uint16_t(before + 1));
        EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::NONE);
        advance_with_heartbeat_ms(2000);
        EXPECT_EQ(vehicle.hold_calls, 0);
    }
}

// the next setpoint sees the new GUIDED also before the next run
TEST_F(CompanionControl, ControlIsBackForTheNextSetpoint)
{
    vehicle.note_guided_target();
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_LAND));
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

// each call of this class, also the hold of a watchdog
TEST_F(CompanionControl, OwnTargetsKeepTheControl)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    const uint16_t before = changes();
    expect_each_setpoint(Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::ACCEPTED);
    advance_with_heartbeat_ms(100);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), before);

    // the vehicle refuses a target and stops
    vehicle.setpoint_works = false;
    vehicle.hold_and_refuse = true;
    EXPECT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::DENIED);
    advance_with_heartbeat_ms(100);
    EXPECT_TRUE(vehicle.in_control());
    vehicle.setpoint_works = true;

    // the hold of the setpoint timeout
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(600);
    ASSERT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    EXPECT_TRUE(vehicle.in_control());

    // the hold of the RC cut-off
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(reason(), Reason::CUT_OFF);
    switch_cutoff_off();
    EXPECT_TRUE(vehicle.in_control());

    // the hold of the loss action. The next target of the operator counts
    lose_heartbeat();
    ASSERT_EQ(reason(), Reason::HEARTBEAT_LOST);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    vehicle.note_guided_target();
    EXPECT_FALSE(vehicle.in_control());
}

// The target comes in the same loop as the RC cut-off, or in the GUIDED of the
// fence. The reason stays, and no hold replaces the target
TEST_F(CompanionControl, TargetOfTheOperatorAndADifferentReason)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.rc_pwm[6] = 1900;
    vehicle.note_guided_target();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(reason(), Reason::CUT_OFF);
    switch_cutoff_off();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);

    select_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_TRUE(vehicle.in_control());
    select_mode(MODE_GUIDED, ModeReason::FENCE_BREACHED);
    ASSERT_EQ(reason(), Reason::FAILSAFE);
    vehicle.note_guided_target();
    advance_with_heartbeat_ms(1000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::FAILSAFE);
}

// The vehicle refuses a target of the companion and stops. The stream of before
// ended: no watchdog and no cut-off gives a second hold
TEST_F(CompanionControl, RefusedTargetThatStopsTheVehicleEndsTheStream)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    vehicle.hold_and_refuse = true;
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.setpoint_works = false;
    ASSERT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::DENIED);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(reason(), Reason::CUT_OFF);
    EXPECT_EQ(vehicle.hold_calls, 0);
    switch_cutoff_off();

    vehicle.setpoint_works = true;
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.setpoint_works = false;
    ASSERT_EQ(vehicle.companion_trajectory(position(5, 0, -10)), Result::DENIED);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_TRUE(vehicle.in_control());
}

// The vehicle sets a target at the entry into GUIDED, at the start of a
// segment and for the fence. A person gives a new speed. These are no targets
// of the operator
TEST_F(CompanionControl, OtherActsKeepTheControl)
{
    const uint16_t before = changes();
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.note_person();
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    // the stream continues: the watchdog holds
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.hold_calls, 1);

    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.note_vehicle_target();
    // the end of the stream does not stop the target of the vehicle
    advance_with_heartbeat_ms(2000);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 1);
    // only the setpoint timeout changed the reason
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // the cut-off does not stop the target of the vehicle
    use_cutoff_channel();
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    vehicle.note_vehicle_target();
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(reason(), Reason::CUT_OFF);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// a target of a disarmed vehicle, or in a different mode, does not take the
// next control
TEST_F(CompanionControl, TargetOutsideOfTheControlHasNoEffect)
{
    hal.util->set_soft_armed(false);
    vehicle.note_guided_target();
    advance_with_heartbeat_ms(50);
    vehicle.note_guided_target();
    EXPECT_EQ(reason(), Reason::DISARMED);
    hal.util->set_soft_armed(true);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());

    for (const uint8_t mode : { MODE_LOITER, MODE_RTL, MODE_AUTO }) {
        select_mode(mode, ModeReason::GCS_COMMAND);
        vehicle.note_guided_target();
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(reason(), Reason::PILOT_MODE_CHANGE);
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        EXPECT_TRUE(vehicle.in_control()) << "mode " << unsigned(mode);
    }
}

// a mode change and a new arm end the state, also between two runs
TEST_F(CompanionControl, ModeChangeAndArmEndTheTargetOfTheOperator)
{
    vehicle.note_guided_target();
    select_mode(MODE_LOITER, ModeReason::SCRIPTING);
    EXPECT_FALSE(vehicle.in_control());
    select_mode(MODE_GUIDED, ModeReason::SCRIPTING);
    EXPECT_TRUE(vehicle.in_control());

    vehicle.note_guided_target();
    ASSERT_FALSE(vehicle.in_control());
    fast_entry(vehicle);
    EXPECT_TRUE(vehicle.companion_mode_allowed(MODE_LAND));
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());

    vehicle.note_guided_target();
    ASSERT_FALSE(vehicle.in_control());
    vehicle.disarm_and_arm();
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());

    vehicle.note_guided_target();
    ASSERT_FALSE(vehicle.in_control());
    hal.util->set_soft_armed(false);
    advance_with_heartbeat_ms(50);
    hal.util->set_soft_armed(true);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

// The end and the start count also with no run between them. The last act wins
TEST_F(CompanionControl, TargetAndGuidedBetweenTwoRuns)
{
    vehicle.note_guided_target();
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    ASSERT_TRUE(vehicle.in_control());

    // the reason is the same as before: only the count shows it
    uint16_t before = changes();
    vehicle.note_guided_target();
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 2));

    before = changes();
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    vehicle.note_guided_target();
    EXPECT_FALSE(vehicle.in_control());
    advance_with_heartbeat_ms(500);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 1));

    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    vehicle.note_guided_target();
    advance_with_heartbeat_ms(500);
    EXPECT_FALSE(vehicle.in_control());
}

// MAV_CMD_DO_REPOSITION selects GUIDED and gives a target. It is one act: the
// companion has no control between the two
TEST_F(CompanionControl, RepositionIsOneAct)
{
    // in GUIDED with control
    uint16_t before = changes();
    vehicle.reposition();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 1));
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // in GUIDED, after a target
    vehicle.reposition();
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 1));

    // from a different mode
    select_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    vehicle.reposition();
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);
    before = changes();
    advance_with_heartbeat_ms(1000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(changes(), before);

    // a takeoff of the station in the same loop as the arm
    hal.util->set_soft_armed(false);
    advance_with_heartbeat_ms(50);
    hal.util->set_soft_armed(true);
    vehicle.disarm_and_arm();
    vehicle.note_guided_target();
    EXPECT_FALSE(vehicle.in_control());
    advance_with_heartbeat_ms(1000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);
}

// The reason replaces "fence off". The fence then does not give the control
TEST_F(FenceControl, TargetOfTheOperatorReplacesTheReasonOfTheFence)
{
    fence_off();
    advance_with_heartbeat_ms(1000);
    ASSERT_EQ(reason(), Reason::FENCE_OFF);
    const uint16_t before = changes();
    vehicle.note_guided_target();
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);
    EXPECT_EQ(changes(), uint16_t(before + 1));
    // no hold with the exception for the fence
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    fence_on();
    advance_with_heartbeat_ms(1000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);

    // a person gives the control back, but the fence is off
    fence_off();
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);
    vehicle.note_same_mode(ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::FENCE_OFF);
    fence_on();
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

// The same for a lost companion: its heartbeat does not give the control
TEST_F(CompanionControl, TargetOfTheOperatorReplacesTheLoss)
{
    lose_heartbeat();
    ASSERT_EQ(reason(), Reason::HEARTBEAT_LOST);
    uint16_t before = changes();
    vehicle.note_guided_target();
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);
    EXPECT_EQ(changes(), uint16_t(before + 1));
    advance_with_heartbeat_ms(1000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 1));
    vehicle.note_same_mode(ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
    EXPECT_EQ(changes(), uint16_t(before + 2));
}

// The station gives a target in a segment. The companion stays out until the
// segment ends, also when the station selects AUTO again
TEST_F(MissionSegment, TargetOfTheOperatorKeepsTheCompanionOutOfTheSegment)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.is_landed = false;
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
    const uint16_t before = changes();
    vehicle.note_guided_target();
    // at once: a new item would be a new segment
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(reason(), Reason::OTHER_TARGET);
    EXPECT_EQ(changes(), uint16_t(before + 1));
    EXPECT_TRUE(vehicle.status().segment);
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::DENIED);
    EXPECT_FALSE(vehicle.companion_segment_refused());

    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    // no heartbeat, and the fence goes off: no loss action
    vehicle.fence.circle_on = false;
    advance_ms(60000);
    vehicle.fence.circle_on = true;
    advance_with_heartbeat_ms(1000);
    EXPECT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());

    // the next segment gives the control
    vehicle.segment_id++;
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());
}

// the segment ends with no companion in control, and a later one starts
TEST_F(MissionSegment, EndOfTheSegmentEndsTheTargetOfTheOperator)
{
    vehicle.is_landed = false;
    vehicle.note_guided_target();
    EXPECT_FALSE(vehicle.companion_mission_change_allowed());
    vehicle.segment_active = false;
    EXPECT_TRUE(vehicle.companion_mission_change_allowed());
    advance_with_heartbeat_ms(1000);
    EXPECT_FALSE(vehicle.in_control());
    vehicle.segment_active = true;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.in_control());

    // a pause with a different mode, then AUTO: the item starts again
    vehicle.note_guided_target();
    ASSERT_FALSE(vehicle.in_control());
    select_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.in_control());

    // GUIDED of a person also gives the control
    vehicle.note_guided_target();
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.in_control());
}

// a target in GUIDED does not refuse the control in the next segment
TEST_F(MissionSegment, TargetInGuidedDoesNotCountInTheSegment)
{
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    vehicle.note_guided_target();
    ASSERT_FALSE(vehicle.in_control());
    select_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    EXPECT_TRUE(vehicle.in_control());
}

// An airspeed is no target. The RC cut-off then does not stop the flight that
// the station commanded, and a stream keeps its watchdog
TEST_F(CompanionControl, AirspeedIsNoTarget)
{
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1100;
    ASSERT_EQ(vehicle.companion_airspeed(20), Result::ACCEPTED);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::AIRSPEED);
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(100);
    ASSERT_FALSE(vehicle.in_control());
    EXPECT_EQ(vehicle.hold_calls, 0);
    switch_cutoff_off();

    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    ASSERT_EQ(vehicle.companion_airspeed(20), Result::ACCEPTED);
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
}

// Vortex: the status says who gave the target that the vehicle has now
TEST_F(CompanionControl, OwnerOfTheTarget)
{
    const auto owner = [this]() {
        return vehicle.status().target_owner;
    };
    EXPECT_EQ(owner(), Owner::NONE);
    // an airspeed is no target
    ASSERT_EQ(vehicle.companion_airspeed(20), Result::ACCEPTED);
    EXPECT_EQ(owner(), Owner::NONE);
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_EQ(owner(), Owner::COMPANION);

    // the target of the station stays when the control comes back, until the
    // next setpoint of the companion
    vehicle.note_guided_target();
    EXPECT_EQ(owner(), Owner::OTHER);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(owner(), Owner::OTHER);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(2000);
    ASSERT_TRUE(vehicle.in_control());
    EXPECT_EQ(owner(), Owner::OTHER);
    // a hold that the vehicle refuses changes nothing
    vehicle.hold_works = false;
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::DENIED);
    EXPECT_EQ(owner(), Owner::OTHER);
    vehicle.hold_works = true;
    ASSERT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_EQ(owner(), Owner::COMPANION);

    // the stream stops, and the vehicle holds by itself
    advance_with_heartbeat_ms(1000);
    ASSERT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    EXPECT_EQ(owner(), Owner::NONE);
    // a hold of the companion is its target
    ASSERT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    EXPECT_EQ(owner(), Owner::COMPANION);
}

// each end of a target of the station. The control came back before it, so
// only the owner shows it
TEST_F(CompanionControl, EndOfTheTargetOfTheStation)
{
    const struct {
        const char *what;
        void (*act)(FakeVehicle &v);
        Owner owner;
    } rows[] = {
        { "nothing",                     [](FakeVehicle &v) { }, Owner::OTHER },
        { "a new speed of the station",  [](FakeVehicle &v) { v.note_person(); }, Owner::OTHER },
        { "a target of the vehicle",     [](FakeVehicle &v) { v.note_vehicle_target(); }, Owner::NONE },
        { "a different mode",            [](FakeVehicle &v) { v.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND); }, Owner::NONE },
        { "GUIDED through a different mode", [](FakeVehicle &v) {
            v.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
            v.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        }, Owner::NONE },
        { "a disarm",                    [](FakeVehicle &v) { hal.util->set_soft_armed(false); }, Owner::NONE },
        { "a disarm and an arm",         [](FakeVehicle &v) { v.disarm_and_arm(); }, Owner::NONE },
    };
    for (const auto &row : rows) {
        hal.util->set_soft_armed(true);
        select_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
        select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        vehicle.note_guided_target();
        vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        advance_with_heartbeat_ms(50);
        ASSERT_TRUE(vehicle.in_control()) << row.what;
        ASSERT_EQ(vehicle.status().target_owner, Owner::OTHER) << row.what;
        row.act(vehicle);
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.status().target_owner, row.owner) << row.what;
    }
    hal.util->set_soft_armed(true);

    // the hold of the loss action
    select_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    vehicle.note_guided_target();
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    const uint16_t holds = vehicle.hold_calls;
    lose_heartbeat();
    ASSERT_EQ(vehicle.hold_calls, holds + 1);
    EXPECT_EQ(vehicle.status().target_owner, Owner::NONE);
}

// a target that the vehicle does not fly has no owner
TEST_F(CompanionControl, NoOwnerOutsideOfTheControl)
{
    hal.util->set_soft_armed(false);
    vehicle.note_guided_target();
    EXPECT_EQ(vehicle.status().target_owner, Owner::NONE);
    hal.util->set_soft_armed(true);
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    vehicle.note_guided_target();
    EXPECT_EQ(vehicle.status().target_owner, Owner::NONE);
}

TEST_F(MissionSegment, OwnerOfTheTargetInTheSegment)
{
    vehicle.note_guided_target();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.status().target_owner, Owner::OTHER);
    vehicle.segment_id++;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.status().target_owner, Owner::NONE);
}

// Vortex: the status has the time limit that is active now
TEST_F(MissionSegment, TimeLimitInTheStatus)
{
    EXPECT_EQ(vehicle.status().segment_limit_ms, 0U);
    // the limits can change while the segment runs
    vehicle.segment_limit_ms = 60000;
    advance_with_heartbeat_ms(50);
    EXPECT_TRUE(vehicle.status().segment);
    EXPECT_EQ(vehicle.status().segment_limit_ms, 60000U);
    // the vehicle keeps the number after the segment. The status does not
    vehicle.segment_active = false;
    advance_with_heartbeat_ms(50);
    EXPECT_FALSE(vehicle.status().segment);
    EXPECT_EQ(vehicle.status().segment_limit_ms, 0U);
    select_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.status().segment_limit_ms, 0U);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (S-80): the front door. One set of checks for each link
// ---------------------------------------------------------------------------

class FrontDoor : public CompanionControl
{
protected:
    void SetUp() override
    {
        CompanionControl::SetUp();
        vehicle.limits_set = true;
        vehicle.is_landed = false;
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
    EXPECT_EQ(vehicle.companion_airspeed(20), Result::ACCEPTED);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::AIRSPEED);
    EXPECT_EQ(vehicle.airspeed_calls, 1);
    EXPECT_EQ(vehicle.status().accepted_count, 6U);
    EXPECT_EQ(vehicle.status().rejected_count, 0U);
}

TEST_F(FrontDoor, StreamedVelocityIsWatched)
{
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(reason(), Reason::SETPOINT_TIMEOUT);
    EXPECT_TRUE(vehicle.in_control());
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
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    sp.acceleration_ned_mss = Vector3f(2, 0, 0.5f);
    EXPECT_EQ(vehicle.companion_trajectory(sp), Result::ACCEPTED);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::ACCELERATION);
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

// The limit of each axis, in the two directions. The tolerance is 2 %, for
// the rounding of a frame change: 1 % above the limit passes, 3 % does not.
// The other axes have 0, so only the named axis can give the result
TEST_F(FrontDoor, EachRateAxisHasItsLimitAndItsTolerance)
{
    const Vector3f limit(radians(180.0f), radians(180.0f), radians(90.0f));
    uint32_t calls = 0;
    for (uint8_t axis = 0; axis < 3; axis++) {
        for (const float sign : { 1.0f, -1.0f }) {
            for (const float factor : { 0.5f, 1.0f, 1.01f, 1.03f, 1.5f }) {
                Vector3f rate;
                rate[axis] = sign * factor * limit[axis];
                // the rates of an attitude setpoint have the same limits
                AP_ExternalControl::AttitudeSetpoint level = attitude(0, 0);
                level.body_rates_rads = rate;
                const Result expected = factor < 1.02f ? Result::ACCEPTED : Result::INVALID;
                EXPECT_EQ(vehicle.companion_attitude(rates(rate.x, rate.y, rate.z)), expected)
                    << "axis " << int(axis) << ", factor " << sign * factor;
                EXPECT_EQ(vehicle.companion_attitude(level), expected)
                    << "attitude, axis " << int(axis) << ", factor " << sign * factor;
                calls += expected == Result::ACCEPTED ? 2 : 0;
                EXPECT_EQ(uint32_t(vehicle.attitude_calls), calls);
            }
        }
    }
    // the limit of yaw is not the limit of roll
    EXPECT_EQ(vehicle.companion_attitude(rates(radians(120.0f), 0, 0)), Result::ACCEPTED);
    EXPECT_EQ(vehicle.companion_attitude(rates(0, 0, radians(120.0f))), Result::INVALID);
}

// up 2.5 m/s and down 1.5 m/s, with the same tolerance. With a thrust the
// climb rate is not commanded, and it has no limit
TEST_F(FrontDoor, ClimbRateOfAnAttitudeHasItsLimitAndItsTolerance)
{
    AP_ExternalControl::AttitudeSetpoint sp = attitude(0, 0);
    for (const bool use_body_rates : { false, true }) {
        sp.use_body_rates = use_body_rates;
        sp.use_thrust = false;
        for (const float factor : { 0.0f, 0.5f, 1.0f, 1.01f, 1.03f, 1.5f }) {
            const Result expected = factor < 1.02f ? Result::ACCEPTED : Result::INVALID;
            const int calls = vehicle.attitude_calls;
            sp.climb_rate_ms = 2.5f * factor;
            EXPECT_EQ(vehicle.companion_attitude(sp), expected) << "up, factor " << factor;
            sp.climb_rate_ms = -1.5f * factor;
            EXPECT_EQ(vehicle.companion_attitude(sp), expected) << "down, factor " << factor;
            EXPECT_EQ(vehicle.attitude_calls, calls + (expected == Result::ACCEPTED ? 2 : 0));
        }
        // the limit down is not the limit up
        sp.climb_rate_ms = 2.0f;
        EXPECT_EQ(vehicle.companion_attitude(sp), Result::ACCEPTED);
        sp.climb_rate_ms = -2.0f;
        EXPECT_EQ(vehicle.companion_attitude(sp), Result::INVALID);

        sp.use_thrust = true;
        sp.climb_rate_ms = 20.0f;
        EXPECT_EQ(vehicle.companion_attitude(sp), Result::ACCEPTED);
    }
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
    // only the takeoff command lifts the vehicle
    vehicle.is_landed = true;
    AP_ExternalControl::AttitudeSetpoint sp = attitude(0, 0);
    sp.thrust = 0.7f;
    EXPECT_EQ(vehicle.companion_attitude(sp), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_attitude(rates(0, 0, 0)), Result::NOT_READY);
    EXPECT_EQ(vehicle.attitude_calls, 0);
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);
    // it is a state: the companion stays in control
    EXPECT_TRUE(vehicle.in_control());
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

// owner ruling S-102: a target below the floor is INVALID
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

    // the floor does not refuse a velocity setpoint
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
    EXPECT_EQ(vehicle.status().last_result, Result::DENIED);
    // a velocity setpoint has no target to check
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::ACCEPTED);
}

// EC-07: a target outside the fence is a refusal from the state of the
// vehicle. When the companion is not in control the control check gives
// NOT_READY first
TEST_F(FrontDoor, PositionOutsideTheFenceIsNotReadyWhenNotInControl)
{
    vehicle.fence_ok = false;
    const Location far_away(100000000, 0, 1000, Location::AltFrame::ABOVE_HOME);

    // not armed
    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_trajectory(position(500, 0, -10)), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_global_position(far_away), Result::NOT_READY);
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);
    hal.util->set_soft_armed(true);

    // armed in a mode that is not GUIDED: the landing of the companion
    ASSERT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    ASSERT_EQ(vehicle.mode, MODE_LAND);
    EXPECT_EQ(vehicle.companion_trajectory(position(500, 0, -10)), Result::NOT_READY);
    EXPECT_EQ(vehicle.companion_global_position(far_away), Result::NOT_READY);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.position_calls, 0);

    // in GUIDED the same target is DENIED
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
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
    EXPECT_EQ(vehicle.companion_airspeed(2000), Result::INVALID);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(NAN, 0, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.velocity_calls, 0);
    EXPECT_EQ(vehicle.trajectory_calls, 0);
    EXPECT_EQ(vehicle.airspeed_calls, 0);
    EXPECT_EQ(vehicle.status().rejected_count, 9U);
    EXPECT_EQ(vehicle.status().last_result, Result::INVALID);
}

// a malformed setpoint is INVALID, also when the companion is not in
// control: the value checks come before the control check
TEST_F(FrontDoor, MalformedSetpointIsRecordedAlsoWhenNotInControl)
{
    hal.util->set_soft_armed(false);
    const uint32_t rejected = vehicle.status().rejected_count;
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(NAN, 0, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_trajectory(AP_ExternalControl::TrajectorySetpoint {}), Result::INVALID);
    EXPECT_EQ(vehicle.companion_trajectory(position(0, 0, -1)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_global_position(Location()), Result::INVALID);
    EXPECT_EQ(vehicle.companion_attitude(attitude(45, 0)), Result::INVALID);
    EXPECT_EQ(vehicle.companion_airspeed(NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, -5), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command(99)), Result::UNSUPPORTED);
    EXPECT_EQ(vehicle.status().last_result, Result::UNSUPPORTED);
    EXPECT_EQ(vehicle.companion_malformed(), Result::INVALID);
    EXPECT_EQ(vehicle.status().rejected_count, rejected + 9U);
    EXPECT_EQ(vehicle.status().last_result, Result::INVALID);

    // also while cut off
    hal.util->set_soft_armed(true);
    use_cutoff_channel();
    vehicle.rc_pwm[6] = 1900;
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(NAN, 0, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::CUT_OFF);
    expect_no_setpoint_reached_the_vehicle();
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
    EXPECT_EQ(vehicle.velocity_calls, 1);
    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_velocity(Vector3f(1, 0, 0), NAN), Result::NOT_READY);
    EXPECT_EQ(vehicle.velocity_calls, 1);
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
    // EC-08: the function has no roll or pitch angle as an input. Thus a
    // forward demand cannot give a vertical speed
    vehicle.yaw_rad = radians(90.0f);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(6, 0, 0), NAN), Result::ACCEPTED);
    EXPECT_NEAR(vehicle.last_velocity.x, 0.0f, 1.0e-5f);
    EXPECT_NEAR(vehicle.last_velocity.y, 6.0f, 1.0e-5f);
    EXPECT_FLOAT_EQ(vehicle.last_velocity.z, 0.0f);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(15, 0, 0), NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_body_velocity(Vector3f(NAN, 0, 0), NAN), Result::INVALID);
}

// EC-02: the takeoff needs an armed vehicle, on the ground, in GUIDED
TEST_F(FrontDoor, TakeoffNeedsArmedLandedGuided)
{
    vehicle.is_landed = true;

    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 0), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, -5), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, NAN), Result::INVALID);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 2.0e6f), Result::INVALID);

    // not armed
    hal.util->set_soft_armed(false);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    hal.util->set_soft_armed(true);

    // in flight
    vehicle.is_landed = false;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 5), Result::DENIED);
    vehicle.is_landed = true;

    // in a mode that is not GUIDED
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::NOT_READY);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);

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

    const uint32_t accepted = vehicle.status().accepted_count;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::ACCEPTED);
    EXPECT_EQ(vehicle.takeoff_calls, 2);
    // the climb is recorded as a command of the companion
    EXPECT_EQ(vehicle.status().accepted_count, accepted + 1U);
    EXPECT_EQ(vehicle.status().setpoint_type, Setpoint::NONE);
}

// EC-02: the fence check uses the end point that the takeoff really has
TEST_F(FrontDoor, TakeoffChecksItsRealEndPoint)
{
    vehicle.is_landed = true;
    vehicle.fence_alt_max_m = 30.0f;

    // above home
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 31), Result::DENIED);
    EXPECT_EQ(vehicle.takeoff_calls, 0);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 29), Result::ACCEPTED);
    EXPECT_EQ(vehicle.takeoff_calls, 1);

    // above the ground, which is higher than home
    vehicle.takeoff_above_ground = true;
    vehicle.ground_m = 25.0f;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::DENIED);
    EXPECT_EQ(vehicle.takeoff_calls, 1);
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 4), Result::ACCEPTED);
    EXPECT_EQ(vehicle.takeoff_calls, 2);

    // and lower than home
    vehicle.ground_m = -20.0f;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 40), Result::ACCEPTED);
    EXPECT_EQ(vehicle.takeoff_calls, 3);

    // the end point is not known
    vehicle.takeoff_target_known = false;
    EXPECT_EQ(vehicle.companion_command(Command::TAKEOFF, 10), Result::DENIED);
    EXPECT_EQ(vehicle.takeoff_calls, 3);
}

TEST_F(FrontDoor, LandReturnAndHoldCommands)
{
    // decision C-4: the hold of the companion is the hold of the vehicle
    // in GUIDED
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::ACCEPTED);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_GUIDED);
    EXPECT_TRUE(vehicle.in_control());

    // the return with the path retrace
    EXPECT_EQ(vehicle.companion_command(Command::RTL, 1.0f), Result::ACCEPTED);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_TRUE(vehicle.last_rtl_smart);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::DDS_COMMAND);
    EXPECT_EQ(vehicle.mode, MODE_RTL);
    EXPECT_FALSE(vehicle.in_control());

    // the hold needs control
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    EXPECT_EQ(vehicle.hold_calls, 1);

    // the return is a safety mode of the companion: it can leave it
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::ACCEPTED);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.mode, MODE_LAND);
    EXPECT_EQ(vehicle.companion_command(Command::RTL, 0.0f), Result::ACCEPTED);
    EXPECT_EQ(vehicle.rtl_calls, 2);
    EXPECT_FALSE(vehicle.last_rtl_smart);

    // the vehicle refuses
    vehicle.land_works = false;
    EXPECT_EQ(vehicle.companion_command(Command::LAND), Result::DENIED);
    vehicle.rtl_works = false;
    EXPECT_EQ(vehicle.companion_command(Command::RTL), Result::DENIED);
    EXPECT_EQ(vehicle.status().last_result, Result::DENIED);
    EXPECT_EQ(vehicle.companion_command(Command(99)), Result::UNSUPPORTED);
}

TEST_F(FrontDoor, HoldDoesNotTakeTheVehicleFromAMission)
{
    // AUTO with no companion segment
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.companion_command(Command::HOLD), Result::NOT_READY);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
    EXPECT_EQ(vehicle.set_mode_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// Vortex F-19, F-22 (owner ruling S-106): the early end of a companion
// segment needs a segment and control
TEST_F(FrontDoor, EndSegmentNeedsAnActiveSegment)
{
    // in GUIDED: no segment. That is a state
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NOT_READY);
    EXPECT_EQ(vehicle.end_segment_calls, 1);
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);
    EXPECT_TRUE(vehicle.in_control());

    // AUTO with no segment: no control
    vehicle.set_mode(MODE_AUTO, ModeReason::GCS_COMMAND);
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::NOT_READY);
    EXPECT_EQ(vehicle.end_segment_calls, 1);

    // in the segment, on the ground, before a take-off item. The companion
    // keeps its control
    vehicle.segment_active = true;
    vehicle.is_landed = true;
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::DENIED);
    EXPECT_EQ(vehicle.end_segment_calls, 1);
    EXPECT_TRUE(vehicle.in_control());

    // on the ground, and no item lifts the vehicle
    vehicle.next_item_lifts = false;
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::ACCEPTED);
    EXPECT_EQ(vehicle.end_segment_calls, 2);

    // in the air each item can follow
    vehicle.next_item_lifts = true;
    vehicle.is_landed = false;
    EXPECT_EQ(vehicle.companion_command(Command::END_SEGMENT), Result::ACCEPTED);
    EXPECT_EQ(vehicle.end_segment_calls, 3);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
}

// Vortex F-19 (target fault): a location with latitude, longitude and
// altitude all zero is not initialised. The front door refuses it before
// each check that reads its altitude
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
// Vortex S-150: the update lock (DDS_UPD_LOCK). While the lease is above 0,
// no source can arm the vehicle. The vehicle counts it down in RAM
// ---------------------------------------------------------------------------

class UpdateLock : public CompanionControl
{
protected:
    // the pre-arm check passes but for the lock: the cut-off channel gives
    // input. The vehicle is on the ground: an armed vehicle has no lock
    void SetUp() override
    {
        CompanionControl::SetUp();
        hal.util->set_soft_armed(false);
        use_cutoff_channel();
        vehicle.rc_pwm[6] = 1100;
    }

    // a write of the parameter from a link, which saves the value. The
    // count runs at the same time
    void write_lock(int16_t value_s)
    {
        vehicle.lock_value = value_s;
        vehicle.lock_saved = value_s;
        vehicle.update();
    }

    bool prearm_ok()
    {
        char text[50] {};
        return vehicle.prearm_check(text, sizeof(text));
    }
};

TEST_F(UpdateLock, LeaseStopsTheArm)
{
    EXPECT_TRUE(prearm_ok());

    // the check reads the parameter: it stops the arm before the next count
    vehicle.lock_value = 30;
    char text[50] {};
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Update in progress (30 s)");
    EXPECT_LT(strlen(text), 50U - strlen("PreArm: "));

    // also with companion control off, and with no RC by design
    config.companion_enabled = false;
    reconfigure();
    EXPECT_FALSE(prearm_ok());
    config.companion_enabled = true;
    config.no_rc_by_design = true;
    reconfigure();
    EXPECT_FALSE(prearm_ok());

    EXPECT_TRUE(vehicle.update_lock_active());

    vehicle.lock_value = 0;
    EXPECT_TRUE(prearm_ok());
    EXPECT_FALSE(vehicle.update_lock_active());

    // a value below 0 is no lease, and a build with no DDS has none
    vehicle.lock_value = -1;
    EXPECT_FALSE(vehicle.update_lock_active());
    vehicle.lock_value = 30;
    vehicle.lock_present = false;
    EXPECT_FALSE(vehicle.update_lock_active());
}

TEST_F(UpdateLock, CountsDownOneSecondAtATimeInRam)
{
    write_lock(30);
    EXPECT_EQ(vehicle.lock_saves, 1);
    advance_ms(999);
    EXPECT_EQ(vehicle.lock_value, 30);
    advance_ms(1);
    EXPECT_EQ(vehicle.lock_value, 29);
    advance_ms(10000);
    EXPECT_EQ(vehicle.lock_value, 19);

    // the count does not save each step
    EXPECT_EQ(vehicle.lock_saved, 30);
    EXPECT_EQ(vehicle.lock_saves, 1);

    char text[50] {};
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Update in progress (19 s)");
}

TEST_F(UpdateLock, ExpiryClearsAndReports)
{
    write_lock(3);
    advance_ms(2950);
    EXPECT_EQ(vehicle.lock_value, 1);
    EXPECT_EQ(vehicle.lock_expired_texts, 0);
    EXPECT_FALSE(prearm_ok());

    advance_ms(50);
    EXPECT_EQ(vehicle.lock_value, 0);
    EXPECT_EQ(vehicle.lock_saved, 0);
    EXPECT_EQ(vehicle.lock_expired_texts, 1);
    EXPECT_EQ(vehicle.lock_cleared_texts, 0);
    EXPECT_TRUE(prearm_ok());

    // one text and one save only
    advance_ms(5000);
    EXPECT_EQ(vehicle.lock_expired_texts, 1);
    EXPECT_EQ(vehicle.lock_saves, 2);
}

TEST_F(UpdateLock, WriteOfZeroClears)
{
    write_lock(30);
    advance_ms(2000);
    write_lock(0);
    EXPECT_EQ(vehicle.lock_value, 0);
    EXPECT_EQ(vehicle.lock_saved, 0);
    EXPECT_EQ(vehicle.lock_cleared_texts, 1);
    EXPECT_EQ(vehicle.lock_expired_texts, 0);
    EXPECT_TRUE(prearm_ok());

    advance_ms(5000);
    EXPECT_EQ(vehicle.lock_cleared_texts, 1);
    EXPECT_EQ(vehicle.lock_expired_texts, 0);
}

TEST_F(UpdateLock, WriteStartsTheCountAgain)
{
    write_lock(30);
    advance_ms(10000);
    EXPECT_EQ(vehicle.lock_value, 20);

    // a shorter lease
    write_lock(25);
    EXPECT_EQ(vehicle.lock_value, 25);
    EXPECT_EQ(vehicle.lock_saved, 25);
    EXPECT_EQ(vehicle.lock_saves, 2);
    advance_ms(999);
    EXPECT_EQ(vehicle.lock_value, 25);
    advance_ms(1);
    EXPECT_EQ(vehicle.lock_value, 24);

    // a longer lease
    write_lock(600);
    advance_ms(1000);
    EXPECT_EQ(vehicle.lock_value, 599);
    EXPECT_EQ(vehicle.lock_saved, 600);
    EXPECT_EQ(vehicle.lock_cleared_texts, 0);
}

TEST_F(UpdateLock, LeaseHoldsAfterAReboot)
{
    write_lock(30);
    advance_ms(10000);
    EXPECT_EQ(vehicle.lock_value, 20);
    EXPECT_EQ(vehicle.lock_saved, 30);

    // the boot reads the saved value
    FakeVehicle rebooted;
    rebooted.time_us = now_us;
    rebooted.lock_value = vehicle.lock_saved;
    rebooted.lock_saved = vehicle.lock_saved;
    rebooted.set_config(config);
    char text[50] {};
    EXPECT_FALSE(rebooted.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Update in progress (30 s)");

    // the value of the boot is not a write: no save, no text
    rebooted.update();
    EXPECT_EQ(rebooted.lock_saves, 0);
    EXPECT_EQ(rebooted.lock_cleared_texts, 0);
    rebooted.time_us += 1000 * 1000ULL;
    rebooted.update();
    EXPECT_EQ(rebooted.lock_value, 29);
    EXPECT_FALSE(rebooted.prearm_check(text, sizeof(text)));
}

// a restart in flight does not depend on the lease. A restart on the ground
// keeps it
TEST_F(UpdateLock, WatchdogResetInFlightClearsTheLease)
{
    for (const bool in_flight : {false, true}) {
        FakeVehicle rebooted;
        rebooted.time_us = now_us;
        rebooted.watchdog_in_flight = in_flight;
        rebooted.lock_value = 1800;
        rebooted.lock_saved = 1800;
        config.no_rc_by_design = true;
        rebooted.set_config(config);
        rebooted.boot();

        // the arm is possible before the first run of the count
        char text[50] {};
        EXPECT_EQ(rebooted.prearm_check(text, sizeof(text)), in_flight);
        EXPECT_EQ(rebooted.update_lock_active(), !in_flight);
        EXPECT_EQ(rebooted.lock_saved, in_flight ? 0 : 1800);
        EXPECT_EQ(rebooted.lock_cleared_texts, in_flight ? 1 : 0);

        // a lease after the landing, with no new boot, stops the arm
        rebooted.update();
        rebooted.lock_value = 600;
        rebooted.update();
        EXPECT_FALSE(rebooted.prearm_check(text, sizeof(text)));
        EXPECT_EQ(rebooted.lock_value, 600);
    }

    // no lease: no save and no text
    FakeVehicle rebooted;
    rebooted.watchdog_in_flight = true;
    rebooted.boot();
    EXPECT_EQ(rebooted.lock_saves, 0);
    EXPECT_EQ(rebooted.lock_cleared_texts, 0);
}

TEST_F(UpdateLock, LeaseHasALimit)
{
    write_lock(5000);
    EXPECT_EQ(vehicle.lock_value, 1800);
    EXPECT_EQ(vehicle.lock_saved, 1800);
    char text[50] {};
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Update in progress (1800 s)");

    // a value below 0 is 0: the lease ends
    write_lock(-5);
    EXPECT_EQ(vehicle.lock_value, 0);
    EXPECT_EQ(vehicle.lock_saved, 0);
    EXPECT_EQ(vehicle.lock_cleared_texts, 1);
    EXPECT_TRUE(prearm_ok());
}

// only the one value 30000 has no count
TEST_F(UpdateLock, ValuesNearHoldAreALease)
{
    for (const int16_t value : {1801, 29999, 30001, 32767}) {
        write_lock(value);
        EXPECT_EQ(vehicle.lock_value, 1800) << value;
        EXPECT_EQ(vehicle.lock_saved, 1800) << value;
        advance_ms(1000);
        EXPECT_EQ(vehicle.lock_value, 1799) << value;
        char text[50] {};
        EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
        EXPECT_STREQ(text, "Update in progress (1799 s)");
        write_lock(0);
        EXPECT_TRUE(prearm_ok());
    }
}

TEST_F(UpdateLock, HoldHasNoEndByTime)
{
    write_lock(30000);
    EXPECT_EQ(vehicle.lock_value, 30000);
    EXPECT_EQ(vehicle.lock_saved, 30000);
    const uint16_t saves = vehicle.lock_saves;

    // longer than the longest lease
    for (uint8_t i = 0; i < 100; i++) {
        advance_ms(20000);
        ASSERT_EQ(vehicle.lock_value, 30000);
    }
    EXPECT_EQ(vehicle.lock_saved, 30000);
    EXPECT_EQ(vehicle.lock_saves, saves);
    EXPECT_EQ(vehicle.lock_expired_texts, 0);
    EXPECT_EQ(vehicle.lock_cleared_texts, 0);

    char text[50] {};
    EXPECT_FALSE(vehicle.prearm_check(text, sizeof(text)));
    EXPECT_STREQ(text, "Update not complete (DDS_UPD_LOCK)");
    // a STATUSTEXT has 50 characters
    EXPECT_LE(strlen("PreArm: ") + strlen(text), 50U);
    EXPECT_TRUE(vehicle.update_lock_active());

    write_lock(0);
    EXPECT_EQ(vehicle.lock_value, 0);
    EXPECT_EQ(vehicle.lock_saved, 0);
    EXPECT_EQ(vehicle.lock_cleared_texts, 1);
    EXPECT_TRUE(prearm_ok());
    advance_ms(5000);
    EXPECT_EQ(vehicle.lock_value, 0);
}

// a lease becomes HOLD, and a person makes a lease from HOLD. The count
// starts at the write
TEST_F(UpdateLock, HoldAfterALeaseAndALeaseAfterHold)
{
    write_lock(30);
    advance_ms(10000);
    write_lock(30000);
    advance_ms(60000);
    EXPECT_EQ(vehicle.lock_value, 30000);

    write_lock(30);
    advance_ms(999);
    EXPECT_EQ(vehicle.lock_value, 30);
    advance_ms(1);
    EXPECT_EQ(vehicle.lock_value, 29);
    EXPECT_EQ(vehicle.lock_cleared_texts, 0);
}

TEST_F(UpdateLock, HoldStaysAfterARestart)
{
    for (const bool in_flight : {false, true}) {
        FakeVehicle rebooted;
        rebooted.time_us = now_us;
        rebooted.watchdog_in_flight = in_flight;
        rebooted.lock_value = 30000;
        rebooted.lock_saved = 30000;
        rebooted.set_config(config);
        rebooted.boot();
        EXPECT_EQ(rebooted.update_lock_active(), !in_flight);
        for (uint8_t i = 0; i < 100; i++) {
            rebooted.update();
            rebooted.time_us += 20000 * 1000ULL;
        }
        rebooted.update();
        EXPECT_EQ(rebooted.lock_value, in_flight ? 0 : 30000);
        EXPECT_EQ(rebooted.lock_saved, in_flight ? 0 : 30000);
        EXPECT_EQ(rebooted.lock_saves, in_flight ? 1 : 0);
        EXPECT_EQ(rebooted.lock_cleared_texts, in_flight ? 1 : 0);
        EXPECT_EQ(rebooted.lock_expired_texts, 0);
    }
}

// a script or a file writes the parameter with no question to the vehicle
TEST_F(UpdateLock, WhileArmedNoWriteStartsALock)
{
    hal.util->set_soft_armed(true);
    uint16_t texts = 0;
    for (const int16_t value : {1, 600, 1800, 30000, 32767}) {
        write_lock(value);
        EXPECT_EQ(vehicle.lock_value, 0) << value;
        EXPECT_EQ(vehicle.lock_saved, 0) << value;
        EXPECT_FALSE(vehicle.update_lock_active()) << value;
        EXPECT_EQ(vehicle.lock_refused_texts, ++texts) << value;
        advance_ms(1000);
        EXPECT_EQ(vehicle.lock_refused_texts, texts) << value;
    }
    EXPECT_EQ(vehicle.lock_cleared_texts, 0);

    // 0 is permitted, and a write of it gives no refusal
    write_lock(0);
    EXPECT_EQ(vehicle.lock_refused_texts, texts);

    // after the disarm nothing comes back, and a new write starts a lock
    hal.util->set_soft_armed(false);
    advance_ms(1000);
    EXPECT_EQ(vehicle.lock_value, 0);
    write_lock(30000);
    EXPECT_EQ(vehicle.lock_value, 30000);
}

// a write at the same time as an arm: the vehicle flies with no lock
TEST_F(UpdateLock, AnArmEndsALockThatStarted)
{
    for (const int16_t value : {600, 30000}) {
        hal.util->set_soft_armed(false);
        write_lock(value);
        hal.util->set_soft_armed(true);
        vehicle.update();
        EXPECT_EQ(vehicle.lock_value, 0) << value;
        EXPECT_EQ(vehicle.lock_saved, 0) << value;
    }
    EXPECT_EQ(vehicle.lock_refused_texts, 2);
}

// a build with no DDS has no lease parameter, and thus no lock
TEST_F(UpdateLock, NoLeaseWithNoParameter)
{
    vehicle.lock_present = false;
    vehicle.lock_value = 30;
    EXPECT_TRUE(prearm_ok());
    advance_ms(2000);
    EXPECT_EQ(vehicle.lock_value, 30);
    EXPECT_EQ(vehicle.lock_saves, 0);
}

#endif // AP_EXTERNAL_CONTROL_ENABLED

AP_GTEST_MAIN()
