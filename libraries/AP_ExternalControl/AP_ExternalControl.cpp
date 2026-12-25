#include "AP_ExternalControl.h"

#if AP_EXTERNAL_CONTROL_ENABLED

#include <AC_Fence/AC_Fence.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>

extern const AP_HAL::HAL& hal;

// Vortex F-19 (EC-24): the RC cut-off switch has hysteresis. It goes on
// at or above the high value. It goes off only at or below the low value,
// and only with valid receiver input. A value below the lowest value is
// no input.
static constexpr uint16_t RC_CUTOFF_PWM_HIGH = 1700;
static constexpr uint16_t RC_CUTOFF_PWM_LOW = 1500;
static constexpr uint16_t RC_CUTOFF_PWM_MIN = 800;
// the largest number of the cut-off channel: NUM_RC_CHANNELS
static constexpr uint8_t RC_CUTOFF_CHANNEL_MAX = 16;

// Vortex F-19: the cut-off goes off only after this time of low values
// with no break. Some receivers give preset values for a short time at a
// loss of the transmitter, and a preset value can be low
static constexpr uint32_t RC_CUTOFF_CLEAR_MS = 500;

// Vortex: the fence counts as off only after this time with no break. A new
// FENCE_TYPE is active only at the next run of AC_Fence::update() (10 Hz).
// Such a short gap must not end the control
static constexpr uint32_t FENCE_OFF_MS = 500;

// Vortex: a companion with a heartbeat that is not older than this is present.
// With no companion the station gets no text about the fence
static constexpr uint32_t FENCE_TEXT_HEARTBEAT_MS = 5000;

// Vortex: the shortest time between two texts about a skipped segment. A
// DO_JUMP item can start the same segment again and again
static constexpr uint32_t SEGMENT_SKIP_TEXT_SPACING_MS = 5000;

// how long a thread waits for the main thread to carry out its request
static constexpr uint32_t ARM_REQUEST_TIMEOUT_MS = 5000;

// Vortex F-19 (owner ruling S-126): the shortest time between two texts
// "Companion requests control"
static constexpr uint32_t CONTROL_REQUEST_TEXT_MS = 10000;

// Largest magnitudes accepted in a setpoint.  They are far beyond what any
// vehicle can do: their job is to keep nonsense, and values that overflow
// when narrowed to single precision, away from the flight code.
static constexpr double SETPOINT_MAX_POSITION_M = 1.0e6;
static constexpr double SETPOINT_MAX_VELOCITY_MS = 1.0e3;
static constexpr double SETPOINT_MAX_ACCELERATION_MSS = 1.0e3;
static constexpr double SETPOINT_MAX_ANGLE_RAD = 1.0e3;
static constexpr double SETPOINT_MAX_RATE_RADS = 1.0e2;

// A setpoint at a limit of the vehicle must pass also after the rounding
// of a frame change. A limit is thus applied with this factor.
static constexpr float LIMIT_TOLERANCE = 1.02f;

// singleton instance
AP_ExternalControl *AP_ExternalControl::singleton;

// return true if a value is finite and no larger than limit. The
// compare does not use fabs(): a board with no double maths has no fabs()
// for a double.
static bool within(const double value, const double limit)
{
    return isfinite(value) && value <= limit && value >= -limit;
}

// return true if all three components are finite and no larger than limit
static bool within(const double x, const double y, const double z, const double limit)
{
    return within(x, limit) && within(y, limit) && within(z, limit);
}

/*
  Vortex F-19 (S-122): the mode reasons of a failsafe action of the vehicle.
  This is the one list. The control status, the mode rule and the mission
  rule use it.
 */
static bool is_failsafe_reason(const ModeReason reason)
{
    switch (reason) {
    case ModeReason::RADIO_FAILSAFE:
    case ModeReason::BATTERY_FAILSAFE:
    case ModeReason::GCS_FAILSAFE:
    case ModeReason::EKF_FAILSAFE:
    case ModeReason::GPS_GLITCH:
    case ModeReason::FENCE_BREACHED:
    case ModeReason::TERRAIN_FAILSAFE:
    case ModeReason::AVOIDANCE:
    case ModeReason::TERMINATE:
    case ModeReason::CRASH_FAILSAFE:
    case ModeReason::VTOL_FAILED_TRANSITION:
    case ModeReason::VTOL_FAILED_TAKEOFF:
    case ModeReason::FAILSAFE:
    case ModeReason::DEADRECKON_FAILSAFE:
    case ModeReason::MODE_TAKEOFF_FAILSAFE:
    case ModeReason::LEAK_FAILSAFE:
    case ModeReason::BAD_DEPTH:
        return true;
    default:
        break;
    }
    return false;
}

/*
  Vortex F-18, F-19 (owner ruling R2 of 2026-12-23): the mode reasons of a
  mode that the companion must not replace or change: each failsafe, and
  the two reasons that the autopilot gives when it continues its action.
 */
static bool is_safety_reason(const ModeReason reason)
{
    return is_failsafe_reason(reason) ||
           // a return that continues with the landing sequence of the
           // mission. The reason of the return is not known here
           reason == ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND ||
           // the mode of a fence action after the fence was set to off
           reason == ModeReason::FENCE_REENABLE;
}

/*
  the mode reasons of a mode that the autopilot selects again after an
  action. The new reason hides who selected that mode before
 */
static bool is_restored_reason(const ModeReason reason)
{
    return reason == ModeReason::AVOIDANCE_RECOVERY ||
           reason == ModeReason::RADIO_FAILSAFE_RECOVERY ||
           reason == ModeReason::FENCE_RETURN_PREVIOUS_MODE;
}

/*
  the mode reasons of a choice of a person: the pilot or the ground
  station. Each other reason is the companion, a failsafe or the
  autopilot itself.
 */
static bool is_pilot_or_gcs_reason(const ModeReason reason)
{
    switch (reason) {
    case ModeReason::RC_COMMAND:            // the mode switch of the pilot
    case ModeReason::AUX_FUNCTION:          // an RC switch of the pilot with a mode function
    case ModeReason::THROTTLE_LAND_ESCAPE:  // the pilot moved the throttle in a landing
    case ModeReason::TOY_MODE:              // a button of the pilot (toy mode)
    case ModeReason::FRSKY_COMMAND:         // the transmitter of the pilot (FrSky telemetry)
    case ModeReason::GCS_COMMAND:           // the ground station
        return true;
    default:
        break;
    }
    return false;
}

bool AP_ExternalControl::arm(AP_Arming::Method method, bool do_arming_checks)
{
    return AP::arming().arm(method, do_arming_checks);
}

bool AP_ExternalControl::disarm(AP_Arming::Method method, bool do_disarm_checks)
{
    return AP::arming().disarm(method, do_disarm_checks);
}

AP_ExternalControl::AP_ExternalControl()
{
    singleton = this;
}

bool AP_ExternalControl::queue_arm_request(bool arm_vehicle)
{
    WITH_SEMAPHORE(sem);
    if (arm_request.pending) {
        // one at a time
        return false;
    }
    arm_request.pending = true;
    arm_request.started = false;
    arm_request.done = false;
    arm_request.arm = arm_vehicle;
    arm_request.result = false;
    // Vortex F-19 (EC-16): each request has a number
    arm_request.id++;
    return true;
}

bool AP_ExternalControl::take_arm_result(bool &result)
{
    WITH_SEMAPHORE(sem);
    if (!arm_request.pending || !arm_request.done) {
        return false;
    }
    result = arm_request.result;
    arm_request.pending = false;
    return true;
}

void AP_ExternalControl::abandon_arm_request()
{
    WITH_SEMAPHORE(sem);
    arm_request.pending = false;
}

bool AP_ExternalControl::arm_from_thread(bool arm_vehicle)
{
    if (!queue_arm_request(arm_vehicle)) {
        return false;
    }
    const uint32_t start_ms = AP_HAL::millis();
    while (AP_HAL::millis() - start_ms < ARM_REQUEST_TIMEOUT_MS) {
        hal.scheduler->delay(1);
        bool result;
        if (take_arm_result(result)) {
            return result;
        }
    }
    abandon_arm_request();
    return false;
}

// carry out an arming request queued by another thread.  Main thread only.
void AP_ExternalControl::run_arm_request()
{
    bool arm_vehicle;
    uint8_t id;
    {
        WITH_SEMAPHORE(sem);
        if (!arm_request.pending || arm_request.started) {
            return;
        }
        arm_request.started = true;
        arm_vehicle = arm_request.arm;
        id = arm_request.id;
    }

    const uint32_t start_ms = now_ms();
    const bool result = companion_arm(arm_vehicle) == Result::ACCEPTED;
    const uint32_t end_ms = now_ms();

    WITH_SEMAPHORE(sem);
    // Vortex F-19 (watchdog fault): the thread of the companion waits for
    // the result and reads no heartbeat in that time. The time of the
    // request thus does not count for the heartbeat watchdog. A heartbeat
    // that came in that time stays as it is.
    if (int32_t(ctrl.watch_ms - start_ms) < 0) {
        ctrl.watch_ms += end_ms - start_ms;
    }

    // Vortex F-19 (EC-16): the other thread can abandon this request and
    // queue a new one while the main thread works. The result is only for
    // the request with the same number.
    if (arm_request.pending && arm_request.id == id) {
        arm_request.result = result;
        arm_request.done = true;
    }
}

/*
  Vortex F-19 (owner ruling S-125): arm or disarm for the companion. Only
  the pilot or the station arms: an arm is always DENIED. The disarm is
  accepted only on the ground, with the disarm checks and the method DDS.
  It is never forced. Main thread only for the disarm.
 */
AP_ExternalControl::Result AP_ExternalControl::companion_arm(bool arm_vehicle)
{
    Result result = Result::ACCEPTED;
    if (arm_vehicle) {
        result = Result::DENIED;
    } else if (sample_cutoff()) {
        result = Result::CUT_OFF;
    } else if (!landed()) {
        result = Result::DENIED;
    } else if (!disarm(AP_Arming::Method::DDS, true)) {
        result = Result::DENIED;
    }
    if (result != Result::ACCEPTED) {
        note_rejected(result);
    }
    return result;
}

void AP_ExternalControl::set_config(const Config &new_config)
{
    WITH_SEMAPHORE(sem);
    config = new_config;
}

/*
  read the RC cut-off switch. The raw receiver input is used so that an
  RC override can never mask the pilot's switch.
  Vortex F-19 (EC-24): the switch has hysteresis, and it stays on when
  the receiver input stops.
 */
bool AP_ExternalControl::sample_cutoff()
{
    uint8_t channel;
    {
        WITH_SEMAPHORE(sem);
        channel = config.rc_cutoff_channel;
    }
    CutoffInput input = CutoffInput::NONE;
    if (channel != 0) {
        const uint16_t pwm = rc_input_pwm(channel);
        if (pwm >= RC_CUTOFF_PWM_HIGH) {
            input = CutoffInput::HIGH;
        } else if (pwm >= RC_CUTOFF_PWM_MIN && pwm <= RC_CUTOFF_PWM_LOW && rc_input_valid()) {
            input = CutoffInput::LOW;
        }
    }

    WITH_SEMAPHORE(sem);
    if (channel == 0) {
        // with no channel there is no cut-off
        ctrl.cutoff = {};
        return false;
    }
    // the time must be sampled with the semaphore held: a different thread
    // can write the start of the low values
    return cutoff_filter(ctrl.cutoff, input, now_ms(), RC_CUTOFF_CLEAR_MS);
}

/*
  Vortex F-19 (EC-24): the filter of the RC cut-off switch. A high value
  sets it at once. It goes off only after clear_ms of low values with no
  other value between them.
 */
bool AP_ExternalControl::cutoff_filter(CutoffFilter &filter, CutoffInput input, uint32_t time_ms, uint32_t clear_ms)
{
    if (input != CutoffInput::LOW) {
        filter.low = false;
        if (input == CutoffInput::HIGH) {
            filter.on = true;
        }
        return filter.on;
    }
    if (!filter.low) {
        filter.low = true;
        filter.low_start_ms = time_ms;
    }
    if (time_ms - filter.low_start_ms >= clear_ms) {
        filter.on = false;
    }
    return filter.on;
}

/*
  Vortex (owner ruling of 2026-12-24): is a fence on that limits the distance
  of the vehicle? The filter is that of the cut-off switch: on at once, off
  after FENCE_OFF_MS with no break.
 */
bool AP_ExternalControl::sample_fence()
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    const bool on = fence_limits_distance();

    WITH_SEMAPHORE(sem);
    // sample the time with the semaphore held, as for the cut-off
    return cutoff_filter(ctrl.fence, on ? CutoffInput::HIGH : CutoffInput::LOW, now_ms(), FENCE_OFF_MS);
#else
    return true;
#endif
}

bool AP_ExternalControl::fence_limits_distance() const
{
    AP_ExternalControl_FenceRule::Fence fence {};
    get_fence(fence);
    return AP_ExternalControl_FenceRule::limits_distance(fence);
}

bool AP_ExternalControl::only_fence_refuses() const
{
    WITH_SEMAPHORE(sem);
    return ctrl.fence_refuses;
}

void AP_ExternalControl::note_fence_refusal()
{
    {
        WITH_SEMAPHORE(sem);
        if (!ctrl.fence_refuses || !ctrl.fence_text_due) {
            return;
        }
        ctrl.fence_text_due = false;
    }
    send_fence_text();
}

/*
  return true if the RC cut-off switch is locking the companion out.
  This function does not change the state. It gives the state of the last
  sample, and it also gives true at once when the raw input is high.
 */
bool AP_ExternalControl::rc_cutoff_active() const
{
    uint8_t channel;
    bool cutoff;
    {
        WITH_SEMAPHORE(sem);
        channel = config.rc_cutoff_channel;
        cutoff = ctrl.cutoff.on;
    }
    if (channel == 0) {
        return false;
    }
    return cutoff || rc_input_pwm(channel) >= RC_CUTOFF_PWM_HIGH;
}

/*
  Vortex F-19 (S-101): the RC cut-off for the gripper. While the DDS client
  does not run (DDS is not enabled, or the client did not start), the gripper
  stays open to the MAVLink link of the companion. Each other right of the
  companion uses companion_cut_off().
 */
bool AP_ExternalControl::companion_locked_out() const
{
    {
        WITH_SEMAPHORE(sem);
        if (!config.companion_running) {
            return false;
        }
    }
    return rc_cutoff_active();
}

/*
  Vortex F-18, F-19 (owner ruling 2026-12-23): the one mode rule of the
  companion. The MAVLink link (GCS_Companion.cpp) and DDS use it.
 */
bool AP_ExternalControl::companion_mode_rule(const ModeRule &rule)
{
    if (rule.cut_off || rule.same_mode) {
        return false;
    }
    if (!rule.armed) {
        return rule.safety_mode || rule.guided;
    }
    return rule.safety_mode && (rule.in_control || rule.own_safety_mode);
}

/*
  the state of the vehicle for the mode rule, read now. The caller sets
  the three inputs of the request.
 */
AP_ExternalControl::ModeRule AP_ExternalControl::mode_rule_state(uint8_t mode, ModeReason reason) const
{
    ModeRule rule {};
    rule.armed = hal.util->get_soft_armed();
    rule.cut_off = companion_cut_off();
    if (!rule.armed) {
        return rule;
    }

    // a failsafe can continue the mode of the companion with no new reason
    // (for example a landing). The mode then belongs to the failsafe
    const bool own_mode = mode_reason_is_companion(reason) && companion_safety_mode(mode) && !failsafe_active();
    const bool guided_control = in_external_control_mode() && mode_permits_control(reason);
    const uint32_t armed_ms = armed_change_ms();
    const TargetPlace place = target_place();

    WITH_SEMAPHORE(sem);
    // a flight of the operator does not end by a mode of the companion
    rule.in_control = guided_control && !ctrl.lost && !operator_refuses_locked(place);
    // a mode from before the arm belongs to the pilot or the station that
    // armed in it. The last refresh can be older than the last mode change
    const bool changed = reason != ctrl.mode_reason || ctrl.mode_entries != ctrl.seen_entries;
    const bool same_arm = ctrl.was_armed && ctrl.armed_ms == armed_ms;
    rule.own_safety_mode = own_mode && same_arm && (ctrl.mode_since_arm || changed);
    return rule;
}

bool AP_ExternalControl::companion_mode_class_allowed(bool safety_mode) const
{
    uint8_t present_mode;
    ModeReason reason;
    if (!get_vehicle_mode(present_mode, reason)) {
        return false;
    }
    ModeRule rule = mode_rule_state(present_mode, reason);
    rule.safety_mode = safety_mode;
    return companion_mode_rule(rule);
}

bool AP_ExternalControl::companion_mode_allowed(uint8_t mode) const
{
    uint8_t present_mode;
    ModeReason reason;
    if (!get_vehicle_mode(present_mode, reason)) {
        return false;
    }
    ModeRule rule = mode_rule_state(present_mode, reason);
    uint8_t guided_mode;
    rule.same_mode = mode == present_mode;
    rule.safety_mode = companion_safety_mode(mode);
    rule.guided = companion_mode(guided_mode) && mode == guided_mode;
    return companion_mode_rule(rule);
}

/*
  Vortex F-18 (owner rulings R2 and R3 of 2026-12-23): the mission rule of
  the companion.
 */
bool AP_ExternalControl::companion_mission_rule(const MissionRule &rule)
{
    if (rule.cut_off) {
        return false;
    }
    if (!rule.armed || !rule.flies_mission) {
        return true;
    }
    if (rule.safety_reason) {
        return false;
    }
    // A person can be near a vehicle that waits on the ground. A new item can
    // be a take-off
    if (rule.on_ground) {
        return false;
    }
    // A new item, or a new start of this one, is a new segment. It would give
    // the control back to the companion
    if (rule.operator_segment) {
        return false;
    }
    // A failsafe can continue a landing sequence with no new reason, and a
    // restored mode can be the mode of a failsafe. One of these signs alone
    // is a mission of the pilot or the station. Two of them are not
    if (rule.landing_sequence) {
        return !rule.failsafe && !rule.restored;
    }
    return !(rule.failsafe && rule.restored);
}

AP_ExternalControl::MissionRule AP_ExternalControl::mission_rule_state(ModeReason reason) const
{
    MissionRule rule {};
    rule.cut_off = companion_cut_off();
    rule.armed = hal.util->get_soft_armed();
    rule.flies_mission = flies_mission(rule.landing_sequence);
    rule.safety_reason = is_safety_reason(reason);
    rule.failsafe = failsafe_active();
    rule.restored = is_restored_reason(reason);
    rule.on_ground = mission_on_ground();
    const bool segment = in_companion_segment();
    const TargetPlace place = target_place();

    WITH_SEMAPHORE(sem);
    rule.operator_segment = segment && operator_refuses_locked(place);
    return rule;
}

/*
  Vortex F-19 (owner ruling R2): a failsafe can also select a guided mode
  (the fence action of a Plane) or a mission, and it can continue the
  mission with no new reason. The companion has no control there.
 */
bool AP_ExternalControl::mode_permits_control(ModeReason reason) const
{
    MissionRule rule = mission_rule_state(reason);
    // the callers have the cut-off as a different input
    rule.cut_off = false;
    // a segment on the ground is a segment of the companion
    rule.on_ground = false;
    // the control has this as a different input: the reason OTHER_TARGET
    rule.operator_segment = false;
    return !rule.safety_reason && companion_mission_rule(rule);
}

bool AP_ExternalControl::companion_segment_refused() const
{
    {
        WITH_SEMAPHORE(sem);
        if (!config.companion_enabled) {
            return false;
        }
    }
    uint8_t mode;
    ModeReason reason;
    return get_vehicle_mode(mode, reason) && in_companion_segment() && !mode_permits_control(reason);
}

/*
  Vortex (owner ruling of 2026-12-24): with no fence that limits the distance
  the companion gets no control in a segment. The vehicle then skips the item
  and the mission continues, as for a segment that a failsafe flies.
  sample_fence() reads the fence now: a mission can switch the fence on in the
  item before the segment. A gap of less than FENCE_OFF_MS does not skip.
 */
bool AP_ExternalControl::companion_segment_skipped()
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    {
        WITH_SEMAPHORE(sem);
        if (!config.companion_enabled)
        {
            return false;
        }
    }
    if (sample_fence()) {
        return false;
    }
    {
        WITH_SEMAPHORE(sem);
        const uint32_t time_ms = now_ms();
        if (ctrl.skip_text_sent && time_ms - ctrl.skip_text_ms < SEGMENT_SKIP_TEXT_SPACING_MS) {
            return true;
        }
        ctrl.skip_text_sent = true;
        ctrl.skip_text_ms = time_ms;
    }
    send_segment_skip_text();
    return true;
#else
    return false;
#endif
}

bool AP_ExternalControl::companion_mission_change_allowed() const
{
    uint8_t mode;
    ModeReason reason;
    if (!get_vehicle_mode(mode, reason)) {
        return false;
    }
    return companion_mission_rule(mission_rule_state(reason));
}

/*
  Vortex F-19 (owner ruling 2026-12-23): when the companion selected
  GUIDED, an arm gives it control. The methods of the pilot, and an arm
  with no person, thus do not arm there. The station can.
 */
bool AP_ExternalControl::arm_method_rule(bool companion_guided, AP_Arming::Method method)
{
    if (!companion_guided) {
        return true;
    }
    switch (method) {
    case AP_Arming::Method::RUDDER:         // the sticks
    case AP_Arming::Method::AUXSWITCH:      // an RC switch, a button and each other aux function
    case AP_Arming::Method::TOYMODE:        // a button of the pilot (toy mode)
    case AP_Arming::Method::AUTO_ARM_ONCE:  // the automatic arm of a Rover after the boot
        return false;
    default:
        break;
    }
    return true;
}

bool AP_ExternalControl::arm_method_allowed(AP_Arming::Method method) const
{
    uint8_t mode;
    uint8_t guided_mode;
    ModeReason reason;
    const bool companion_guided = get_vehicle_mode(mode, reason) && companion_mode(guided_mode) &&
                                  mode == guided_mode && mode_reason_is_companion(reason);
    return arm_method_rule(companion_guided, method);
}

/*
  Vortex F-19 (S-123, R2): the fence is off, and the vehicle is still in the
  mode of its action. The pilot or the station can select that mode again.
  A fence action that is not complete (FENCE_BREACHED) keeps the mode.
 */
bool AP_ExternalControl::person_takes_mode_of_fence(ModeReason present, ModeReason selected)
{
    return present == ModeReason::FENCE_REENABLE && is_pilot_or_gcs_reason(selected);
}

// raw receiver input for an RC channel (numbered from 1), 0 if not available
uint16_t AP_ExternalControl::rc_input_pwm(uint8_t channel) const
{
    if (channel == 0 || channel > hal.rcin->num_channels()) {
        return 0;
    }
    return hal.rcin->read(channel - 1);
}

// true if the receiver gives input now and the vehicle has no RC failsafe
bool AP_ExternalControl::rc_input_valid() const
{
#if AP_RC_CHANNEL_ENABLED
    return rc().has_valid_input();
#else
    return true;
#endif
}

// true if a failsafe of the vehicle is active now: radio, battery, station or EKF
bool AP_ExternalControl::failsafe_active() const
{
    return AP_Notify::flags.failsafe_radio || AP_Notify::flags.failsafe_battery ||
           AP_Notify::flags.failsafe_gcs || AP_Notify::flags.failsafe_ekf;
}

// current vehicle mode and the reason it was entered, false if there is no vehicle
bool AP_ExternalControl::get_vehicle_mode(uint8_t &mode, ModeReason &reason) const
{
    const AP_Vehicle *vehicle = AP::vehicle();
    if (vehicle == nullptr) {
        return false;
    }
    mode = vehicle->get_mode();
    reason = vehicle->get_control_mode_reason();
    return true;
}

uint32_t AP_ExternalControl::now_ms() const
{
    return AP_HAL::millis();
}

// the defaults of the vehicle interface: a vehicle with no backend
bool AP_ExternalControl::get_limits(Limits &limits) const
{
    return false;
}

bool AP_ExternalControl::companion_mode(uint8_t &mode) const
{
    return false;
}

bool AP_ExternalControl::landed() const
{
    return true;
}

// Vortex: only the functions for AP_DDS use the next functions. With no watchdogs in
// the build there is no AP_DDS, and they do nothing
bool AP_ExternalControl::set_vehicle_mode(uint8_t mode)
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    AP_Vehicle *vehicle = AP::vehicle();
    if (vehicle == nullptr) {
        return false;
    }
    return vehicle->set_mode(mode, ModeReason::DDS_COMMAND);
#else
    return false;
#endif
}

bool AP_ExternalControl::start_takeoff(float alt_m)
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    AP_Vehicle *vehicle = AP::vehicle();
    if (vehicle == nullptr) {
        return false;
    }
    return vehicle->start_takeoff(alt_m);
#else
    return false;
#endif
}

bool AP_ExternalControl::takeoff_target(float alt_m, Location &loc) const
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    if (!get_current_location(loc)) {
        return false;
    }
    loc.set_alt_m(alt_m, Location::AltFrame::ABOVE_HOME);
    return true;
#else
    return false;
#endif
}

bool AP_ExternalControl::get_yaw_rad(float &yaw_rad) const
{
    yaw_rad = AP::ahrs().get_yaw_rad();
    return true;
}

bool AP_ExternalControl::get_current_location(Location &loc) const
{
    return AP::ahrs().get_location(loc);
}

bool AP_ExternalControl::local_position_to_location(const Vector3p &position_ned_m, Location &loc) const
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    // without an origin the offset would be taken from latitude and longitude zero
    Location origin;
    if (!AP::ahrs().get_origin(origin)) {
        return false;
    }
    loc = Location::from_ekf_offset_NED_m(position_ned_m, Location::AltFrame::ABOVE_ORIGIN);
    return true;
#else
    return false;
#endif
}

bool AP_ExternalControl::height_above_home_m(const Location &loc, float &height_m) const
{
    return loc.get_alt_m(Location::AltFrame::ABOVE_HOME, height_m);
}

bool AP_ExternalControl::inside_fence(const Location &loc) const
{
#if AP_FENCE_ENABLED
    AC_Fence *fence = AP::fence();
    if (fence != nullptr) {
        return fence->check_destination_within_fence(loc);
    }
#endif
    return true;
}

/*
  Vortex: the state of the fence. AC_Fence::present() is not sufficient: it
  is true for a polygon fence that has only exclusion zones.
  The caller is the main thread or holds the scheduler semaphore. AC_Fence
  loads new zones in the main thread, in one call. Thus the zones that this
  function reads are complete.
  With no watchdogs in the build only Copter reads it (the landing on a target
  that moves, and the Return). A different vehicle then has no fence here.
 */
void AP_ExternalControl::get_fence(AP_ExternalControl_FenceRule::Fence &fence) const
{
#if AP_FENCE_ENABLED && (AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED || APM_BUILD_COPTER_OR_HELI)
    const AC_Fence *ac_fence = AP::fence();
    if (ac_fence == nullptr) {
        return;
    }
    const uint8_t enabled = ac_fence->get_enabled_fences();
    const AC_PolyFence_loader &zones = ac_fence->polyfence();
    fence.action_acts = fence_action_acts(int16_t(ac_fence->get_action()));
    fence.circle_on = (enabled & AC_FENCE_TYPE_CIRCLE) != 0;
    fence.circle_radius_m = ac_fence->get_radius_m();
    fence.polygon_on = (enabled & AC_FENCE_TYPE_POLYGON) != 0;
    fence.polygon_loaded = zones.loaded();
    fence.inclusion_zones = uint16_t(zones.get_inclusion_polygon_count()) + zones.get_inclusion_circle_count();
#endif
}

void AP_ExternalControl::send_fence_text()
{
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Companion: switch the fence on");
}

void AP_ExternalControl::send_segment_skip_text()
{
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Guided segment: fence off, skipped");
}

void AP_ExternalControl::send_control_request_text()
{
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Companion requests control");
}

void AP_ExternalControl::send_silence_text(bool back)
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    if (back) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ExtCtrl: companion heartbeat is back");
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: no heartbeat from the companion");
    }
#endif
}

// set the reason of the status. Must be called with the semaphore held
void AP_ExternalControl::set_reason_locked(ControlReason reason)
{
    if (ctrl.reason != reason) {
        ctrl.change_count++;
    }
    ctrl.reason = reason;
}

/*
  Vortex F-19 (S-122): why control ended. The disarm and the RC cut-off
  come first. A segment that ended in the same mode (AUTO continues) is
  the end of the segment. Else the reason of the new mode gives it.
 */
AP_ExternalControl::ControlReason AP_ExternalControl::end_reason(bool armed, bool cutoff, bool segment_ended, bool safety_mode, ModeReason mode_reason) const
{
    if (!armed) {
        return ControlReason::DISARMED;
    }
    if (cutoff) {
        return ControlReason::CUT_OFF;
    }
    if (segment_ended) {
        return ControlReason::SEGMENT_END;
    }
    if (safety_mode || is_failsafe_reason(mode_reason)) {
        return ControlReason::FAILSAFE;
    }
    if (is_pilot_or_gcs_reason(mode_reason)) {
        return ControlReason::PILOT_MODE_CHANGE;
    }
    if (mode_reason_is_companion(mode_reason)) {
        return ControlReason::COMPANION_MODE_CHANGE;
    }
    return ControlReason::OTHER_MODE_CHANGE;
}

/*
  Vortex F-19 (owner ruling S-122): the mode is the authority. The
  companion is in control while the vehicle is armed, in GUIDED or in a
  companion segment that no safety reason selected (R2), the RC cut-off is
  off, a fence limits the distance, the operator gave no target and the
  companion was not lost.
  This function sees the start and the end of control:
  - at the start (also at the start of a new segment) the watchdogs start
    from now and forget the stream of an earlier control;
  - at the end the status gets the reason. When the RC cut-off or the fence
    ends control while the vehicle follows the companion, the vehicle holds.
  - when only the fence refuses the control, the status gets the reason
    also if there was no control before. A companion that is present gives
    one text.
  - a target of the station or of a script ends the control (owner ruling of
    2026-12-25), and it takes the place of the reasons "fence off" and
    "companion lost". The vehicle does not hold: it flies to that target.
  The state "companion lost" ends at a disarm and when a person selects GUIDED
  or a segment again (AP_ExternalControl_LossWait::loss_ends()).
 */
bool AP_ExternalControl::refresh_control()
{
    uint8_t mode = 0;
    ModeReason mode_reason = ModeReason::UNKNOWN;
    const bool have_vehicle = get_vehicle_mode(mode, mode_reason);
    const bool cutoff = sample_cutoff();
    const bool fence = sample_fence();
    const bool armed = hal.util->get_soft_armed();
    const uint32_t armed_ms = armed_change_ms();
    const bool guided = have_vehicle && in_external_control_mode();
    const bool in_mode = guided && mode_permits_control(mode_reason);
    const bool safety_mode = guided && !in_mode;
    const bool segment = in_mode && in_companion_segment();
    const uint32_t segment_id = segment ? companion_segment_id() : 0;
    const uint32_t segment_limit_ms = segment ? segment_time_limit_ms() : 0;
    const bool hold_mode = have_vehicle && companion_hold_mode(mode);
    const uint32_t time_ms = now_ms();
    const TargetPlace place = target_place();

    bool hold_now = false;
    bool fence_text = false;
    bool now;
    {
        WITH_SEMAPHORE(sem);
        const bool new_segment = segment && (!ctrl.segment || segment_id != ctrl.segment_id);
        // Vortex: the vehicle can change its mode, or its arm state, two
        // times between two runs. The present state is then the same as
        // before. The counter and the time show the change
        const bool new_arm = armed && (!ctrl.was_armed || armed_ms != ctrl.armed_ms);
        const bool new_entry = new_arm || ctrl.mode_entries != ctrl.seen_entries;
        if (new_arm) {
            loss_wait.stop();
            ctrl.wait_returns = false;
        }
        if (new_entry && is_pilot_or_gcs_reason(mode_reason)) {
            // also a selection of AUTO before the mission reaches its segment
            ctrl.person_since_loss = true;
        }
        const AP_ExternalControl_LossWait::LossState loss_state {
            .armed = armed,
            .in_mode = in_mode,
            .was_in_mode = ctrl.was_in_mode,
            .new_entry = new_entry,
            .segment = segment,
            .new_segment = new_segment,
            .person = ctrl.person_since_loss,
        };
        if (ctrl.lost && AP_ExternalControl_LossWait::loss_ends(loss_state)) {
            ctrl.lost = false;
            ctrl.change_count++;
        }
        if (!ctrl.lost || !segment) {
            ctrl.segment_loss_due = false;
        } else if (new_segment) {
            // Vortex: the mission, or the lost companion, started this
            // segment. A wait of the segment before it continues. Else the
            // segment gets its own loss action, after the time limit of the
            // heartbeat
            if (loss_wait.active() && ctrl.segment) {
                ctrl.wait_segment_id = segment_id;
            } else {
                ctrl.segment_loss_due = true;
                ctrl.watch_ms = time_ms;
            }
        }
        ctrl.operator_target = armed && operator_refuses_locked(place);
        ctrl.operator_flies = ctrl.operator_flies && armed && at_operator_place_locked(place);
        ctrl.guided_again = false;
        const bool operator_refuses = in_mode && !cutoff && ctrl.operator_target;
        const bool permitted = armed && in_mode && !cutoff && !ctrl.lost && !ctrl.operator_target;
        const bool fence_refuses = permitted && !fence;
        now = permitted && fence;
        const bool was = ctrl.in_control;
        if (fence_refuses && (!ctrl.fence_refuses || new_entry)) {
            set_reason_locked(ControlReason::FENCE_OFF);
            ctrl.fence_text_due = true;
        }
        if (fence_refuses && (!ctrl.fence_refuses || new_segment)) {
            ctrl.fence_refuse_ms = time_ms;
            ctrl.fence_end_done = false;
        }
        ctrl.fence_refuses = fence_refuses;
        if (operator_refuses) {
            if (was) {
                // the end of control counts below
                ctrl.reason = ControlReason::OTHER_TARGET;
            } else {
                set_reason_locked(ControlReason::OTHER_TARGET);
            }
        }
        const AP_ExternalControl_LossWait::FenceEnd fence_end {
            .was_in_control = was,
            .fence_refuses = fence_refuses,
            .segment = segment,
            .new_entry = new_entry,
            .present = ctrl.present,
            .person = ctrl.person_flies,
        };
        if (AP_ExternalControl_LossWait::fence_ends_flight(fence_end)) {
            ctrl.fence_wait_due = true;
        } else if (!fence_refuses || new_entry) {
            ctrl.fence_wait_due = false;
        }
        if (fence_refuses && ctrl.fence_text_due &&
            ((was && ctrl.present) ||
             (ctrl.heartbeat_seen && now_ms() - ctrl.last_heartbeat_ms <= FENCE_TEXT_HEARTBEAT_MS))) {
            ctrl.fence_text_due = false;
            fence_text = true;
        }
        if (was && !now) {
            // the loss action gave its own reason, and so did the fence and
            // the target of the operator
            if (!ctrl.lost && !fence_refuses && !operator_refuses) {
                const bool segment_ended = ctrl.segment && !segment && !safety_mode && mode == ctrl.mode;
                set_reason_locked(end_reason(armed, cutoff, segment_ended, safety_mode, mode_reason));
            }
            hold_now = (cutoff || fence_refuses) && ctrl.following && armed && in_mode;
            ctrl.streaming = false;
            ctrl.following = false;
        }
        if (was && now && new_entry && (new_arm || mode == ctrl.mode)) {
            // Vortex: the control ended and started again after the last run
            set_reason_locked(new_arm ? ControlReason::DISARMED : end_reason(armed, cutoff, false, false, mode_reason));
            ctrl.change_count++;
        }
        if (now && (!was || new_segment || new_entry)) {
            // the start of control: the watchdogs start from now. The
            // companion is present if its last heartbeat is not too old.
            // Sample the time here: a different thread writes that heartbeat
            ctrl.watch_ms = time_ms;
            ctrl.present = ctrl.heartbeat_seen && now_ms() - ctrl.last_heartbeat_ms <= heartbeat_limit_ms();
            ctrl.streaming = false;
            ctrl.following = false;
            ctrl.setpoint_type = SetpointType::NONE;
        }
        if (was != now || ctrl.mode != mode || ctrl.segment != segment || ctrl.reported_cutoff != cutoff) {
            ctrl.change_count++;
        }
        // the owner of the mode for the mode rule: was the present mode
        // selected after the arm?
        if (!armed || new_arm) {
            ctrl.mode_since_arm = false;
        } else if (ctrl.mode_reason != mode_reason || new_entry) {
            ctrl.mode_since_arm = true;
        }
        const AP_ExternalControl_LossWait::ModeState mode_state {
            .armed = armed,
            .holds = hold_mode,
            .by_companion = mode_reason_is_companion(mode_reason),
            .since_arm = ctrl.mode_since_arm,
        };
        const bool own_hold = AP_ExternalControl_LossWait::own_hold(mode_state);
        if (own_hold && new_entry) {
            // the heartbeat has its full time from the start of the hold
            ctrl.watch_ms = time_ms;
            ctrl.own_hold_lost = false;
        }
        if (own_hold && cutoff) {
            // the RC cut-off switch is an act of a person
            ctrl.person_flies = true;
        }
        ctrl.own_hold = own_hold;
        ctrl.was_armed = armed;
        ctrl.armed_ms = armed_ms;
        ctrl.seen_entries = ctrl.mode_entries;
        ctrl.mode_reason = mode_reason;
        ctrl.in_control = now;
        ctrl.was_in_mode = in_mode;
        ctrl.segment = segment;
        ctrl.segment_id = segment_id;
        ctrl.segment_limit_ms = segment_limit_ms;
        ctrl.mode = mode;
        ctrl.reported_cutoff = cutoff;
    }

    if (hold_now) {
        const OwnCall own(*this);
        if (!hold()) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: hold failed");
        }
    }
    if (fence_text) {
        send_fence_text();
    }
    return now;
}

/*
  Vortex F-19 (owner ruling S-122): proof of life from the companion. It
  counts only with a counter that is not the counter of the last heartbeat
  that counted. It ends the state "companion lost".
 */
void AP_ExternalControl::heartbeat(uint32_t counter)
{
    WITH_SEMAPHORE(sem);
    if (ctrl.heartbeat_seen && counter == ctrl.last_counter) {
        return;
    }
    ctrl.last_counter = counter;
    ctrl.heartbeat_seen = true;
    const uint32_t time_ms = now_ms();
    ctrl.last_heartbeat_ms = time_ms;
    ctrl.watch_ms = time_ms;
    ctrl.present = true;
    ctrl.own_hold_lost = false;
    if (ctrl.lost) {
        ctrl.lost = false;
        ctrl.change_count++;
    }
}

/*
  Vortex F-19 (owner ruling S-126): the companion asks for control. The
  station or the pilot gives it with a choice of GUIDED. This changes no
  state. At most one text in CONTROL_REQUEST_TEXT_MS.
 */
bool AP_ExternalControl::request_control()
{
    const uint32_t time_ms = now_ms();
    {
        WITH_SEMAPHORE(sem);
        if (ctrl.request_text_sent && time_ms - ctrl.request_text_ms < CONTROL_REQUEST_TEXT_MS) {
            return false;
        }
        ctrl.request_text_sent = true;
        ctrl.request_text_ms = time_ms;
    }
    send_control_request_text();
    return true;
}

bool AP_ExternalControl::in_control() const
{
    WITH_SEMAPHORE(sem);
    return ctrl.in_control;
}

// Vortex F-19 (S-122): the link to the companion stopped. Any thread.
void AP_ExternalControl::note_link_lost()
{
    WITH_SEMAPHORE(sem);
    ctrl.link_lost_event = true;
}

/*
  true if no valid heartbeat came in the heartbeat time limit since the
  start of control. Must be called with the semaphore held.
 */
bool AP_ExternalControl::heartbeat_expired_locked(uint32_t time_ms) const
{
    return time_ms - ctrl.watch_ms > heartbeat_limit_ms();
}

void AP_ExternalControl::note_setpoint(SetpointType type, bool streaming)
{
    WITH_SEMAPHORE(sem);
    ctrl.last_setpoint_ms = now_ms();
    if (!ctrl.present) {
        // the companion shows itself. In a segment the time limit runs
        // from the start of the segment
        ctrl.present = true;
        if (!ctrl.segment) {
            ctrl.watch_ms = ctrl.last_setpoint_ms;
        }
    }
    ctrl.companion_acted = true;
    ctrl.have_setpoint = true;
    ctrl.setpoint_type = type;
    if (type != SetpointType::AIRSPEED) {
        // Vortex: an airspeed is no target. The vehicle continues to the
        // target that it has, also when the station gave it
        ctrl.following = true;
        ctrl.streaming = streaming;
        ctrl.person_flies = false;
    }
    ctrl.last_result = Result::ACCEPTED;
    ctrl.accepted_count++;
}

bool AP_ExternalControl::note_guided_target()
{
    const bool guided = hal.util->get_soft_armed() && in_external_control_mode();
    const TargetPlace place = target_place();
    {
        WITH_SEMAPHORE(sem);
        ctrl.streaming = false;
        ctrl.following = false;
        ctrl.operator_flies = false;
        if (ctrl.own_call) {
            return true;
        }
        note_person_locked(true);
        if (!guided) {
            return false;
        }
        ctrl.operator_target = true;
        ctrl.operator_flies = true;
        ctrl.operator_place = place;
        // a selection of GUIDED before this target does not count any more
        ctrl.guided_again = false;
        // a heartbeat must not give the control back
        ctrl.lost = false;
    }
    // the end of control counts now: a person can give the control back
    // before the next run
    UNUSED_RESULT(refresh_control());
    return false;
}

void AP_ExternalControl::note_vehicle_target()
{
    WITH_SEMAPHORE(sem);
    ctrl.streaming = false;
    ctrl.following = false;
    ctrl.operator_flies = false;
}

AP_ExternalControl::TargetPlace AP_ExternalControl::target_place() const
{
    TargetPlace place {};
    place.armed_ms = armed_change_ms();
    place.segment_id = in_companion_segment() ? companion_segment_id() : 0;

    WITH_SEMAPHORE(sem);
    place.mode_entries = ctrl.mode_entries;
    return place;
}

bool AP_ExternalControl::operator_refuses_locked(const TargetPlace &place) const
{
    return ctrl.operator_target && !ctrl.guided_again && at_operator_place_locked(place);
}

bool AP_ExternalControl::at_operator_place_locked(const TargetPlace &place) const
{
    return place.mode_entries == ctrl.operator_place.mode_entries &&
           place.armed_ms == ctrl.operator_place.armed_ms &&
           place.segment_id == ctrl.operator_place.segment_id;
}

void AP_ExternalControl::note_mode_entry()
{
    WITH_SEMAPHORE(sem);
    ctrl.mode_entries++;
    ctrl.person_flies = false;
}

// Vortex: the time of the last arm or disarm
uint32_t AP_ExternalControl::armed_change_ms() const
{
    return hal.util->get_last_armed_change();
}

void AP_ExternalControl::note_person()
{
    WITH_SEMAPHORE(sem);
    note_person_locked(true);
}

// takes_flight: false for an act that gives the vehicle no target
void AP_ExternalControl::note_person_locked(bool takes_flight)
{
    ctrl.person = true;
    ctrl.person_since_loss = true;
    ctrl.person_flies = ctrl.person_flies || takes_flight;
}

void AP_ExternalControl::note_same_mode(ModeReason reason)
{
    if (is_pilot_or_gcs_reason(reason)) {
        // a selection of AUTO in a segment does not count: the companion
        // stays out until the segment ends
        uint8_t mode;
        uint8_t guided_mode;
        ModeReason mode_reason;
        const bool guided = get_vehicle_mode(mode, mode_reason) && companion_mode(guided_mode) && mode == guided_mode;
        // GUIDED again: the vehicle continues to its last target. In a hold of
        // the companion the new reason of the mode is sufficient
        WITH_SEMAPHORE(sem);
        note_person_locked(false);
        ctrl.guided_again = guided;
    }
}

void AP_ExternalControl::note_rejected(Result why)
{
    WITH_SEMAPHORE(sem);
    ctrl.last_result = why;
    ctrl.rejected_count++;
}

// carry out the configured loss action
void AP_ExternalControl::do_loss_action(LossAction action, const char *cause, bool smart, bool holds)
{
    const OwnCall own(*this);
    switch (action) {
    case LossAction::RTL:
        if (return_to_launch(smart, ModeReason::FAILSAFE)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: %s, returning", cause);
            return;
        }
        FALLTHROUGH;
    case LossAction::LAND:
        if (land(ModeReason::FAILSAFE)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: %s, landing", cause);
            return;
        }
        FALLTHROUGH;
    case LossAction::HOLD:
        break;
    }
    if (holds || hold()) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: %s, holding", cause);
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: %s, hold failed", cause);
    }
}

// Vortex: has_failsafed() counts with each action of the battery failsafe,
// also with none, and for a monitor that gives no data
AP_ExternalControl_LossWait::Battery AP_ExternalControl::loss_wait_battery() const
{
#if AP_BATTERY_ENABLED
    if (AP::battery().has_failsafed()) {
        return AP_ExternalControl_LossWait::Battery::RETURN;
    }
#endif
    return AP_ExternalControl_LossWait::Battery::GOOD;
}

bool AP_ExternalControl::loss_waits_locked() const
{
    return config.companion_enabled && config.loss_action == LossAction::HOLD &&
           AP_ExternalControl_LossWait::limit_wait_s(config.loss_wait_s) != 0;
}

/*
  Vortex: carry out the loss action. The action "hold" starts the wait before
  the return if DDS_LOSS_WAIT is set. A wait that runs continues with its time.
 */
void AP_ExternalControl::start_loss_action(LossAction action, LossCause loss_cause)
{
    const bool fence = loss_cause == LossCause::FENCE;
    const bool holds = loss_cause != LossCause::COMPANION;
    const char *cause = fence ? "fence off" : "companion lost";
    uint16_t left_s = 0;
    if (action == LossAction::HOLD) {
        WITH_SEMAPHORE(sem);
        const uint16_t wait_s = AP_ExternalControl_LossWait::limit_wait_s(config.loss_wait_s);
        if (wait_s != 0) {
            const uint32_t time_ms = now_ms();
            if (!wait_mode_agrees_locked()) {
                loss_wait.stop();
            }
            loss_wait.start(time_ms, fence);
            left_s = loss_wait.first_text(time_ms, wait_s);
            ctrl.wait_entry = ctrl.seen_entries;
            ctrl.wait_segment = ctrl.segment;
            ctrl.wait_segment_id = ctrl.segment_id;
            ctrl.wait_own_hold = loss_cause == LossCause::OWN_HOLD;
            ctrl.wait_again = false;
            // an act from before the loss does not count
            ctrl.person = false;
            ctrl.companion_acted = false;
        }
    }
    if (left_s == 0 || !flies()) {
        // no wait, or no return from the ground
        if (action != LossAction::HOLD || !holds) {
            do_loss_action(action, cause);
        }
        return;
    }
    if (loss_wait_battery() != AP_ExternalControl_LossWait::Battery::GOOD) {
        // the next run gives the return
        return;
    }
    if (!holds) {
        const OwnCall own(*this);
        if (!hold()) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: %s, hold failed", cause);
            return;
        }
    }
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: %s, holding, home in %u s", cause, unsigned(left_s));
}

// Vortex: true if the vehicle is in the mode, and in the segment item, in
// which the wait started, and no safety reason selected the mode. A person who
// selects the hold of the companion again is the new owner of that mode:
// ctrl.person then ends the wait with its text
bool AP_ExternalControl::wait_mode_agrees_locked() const
{
    bool in_mode = ctrl.was_in_mode;
    if (ctrl.wait_again) {
        // a different failsafe can take the same mode, for example the fence
        in_mode = ctrl.mode_reason == ModeReason::FAILSAFE || ctrl.person;
    } else if (ctrl.wait_own_hold) {
        in_mode = ctrl.own_hold || ctrl.person;
    }
    return in_mode && ctrl.seen_entries == ctrl.wait_entry &&
           ctrl.segment == ctrl.wait_segment && ctrl.segment_id == ctrl.wait_segment_id;
}

bool AP_ExternalControl::loss_wait_active() const
{
    WITH_SEMAPHORE(sem);
    return loss_wait.active() && ctrl.mode_entries == ctrl.wait_entry && !ctrl.person && wait_mode_agrees_locked();
}

bool AP_ExternalControl::loss_wait_on() const
{
    WITH_SEMAPHORE(sem);
    return loss_waits_locked();
}

/*
  Vortex: the wait after a lost position. The mode has a safety reason, so the
  companion does not get the control in it, and it cannot select a mode. Its
  heartbeat thus does not end this wait.
 */
uint16_t AP_ExternalControl::start_loss_wait_again()
{
    const bool good = loss_wait_battery() == AP_ExternalControl_LossWait::Battery::GOOD;
    WITH_SEMAPHORE(sem);
    if (!loss_waits_locked()) {
        return 0;
    }
    const uint32_t time_ms = now_ms();
    loss_wait.stop();
    loss_wait.start(time_ms, loss_wait.fence());
    // the next run of refresh_control() sees this mode
    ctrl.wait_entry = ctrl.mode_entries;
    ctrl.wait_segment = false;
    ctrl.wait_segment_id = 0;
    ctrl.wait_own_hold = false;
    ctrl.wait_again = true;
    ctrl.person = false;
    ctrl.companion_acted = false;
    const uint16_t left_s = loss_wait.first_text(time_ms, AP_ExternalControl_LossWait::limit_wait_s(config.loss_wait_s));
    return good ? left_s : 0;
}

// Vortex: the return at the end of the wait: on the same way, or on the
// straight line with a low battery
void AP_ExternalControl::do_wait_return(bool battery_low, bool holds)
{
    const char *cause = "battery low";
    if (!battery_low) {
        WITH_SEMAPHORE(sem);
        cause = loss_wait.fence() ? "fence off" : "companion lost";
    }
    do_loss_action(LossAction::RTL, cause, !battery_low, holds);
    WITH_SEMAPHORE(sem);
    ctrl.wait_returns = true;
    ctrl.return_entry = ctrl.mode_entries;
}

bool AP_ExternalControl::loss_wait_returns() const
{
    uint8_t mode;
    ModeReason reason;
    if (!get_vehicle_mode(mode, reason)) {
        return false;
    }
    WITH_SEMAPHORE(sem);
    return ctrl.wait_returns && ctrl.mode_entries == ctrl.return_entry && reason == ModeReason::FAILSAFE;
}

void AP_ExternalControl::start_loss_return_again()
{
    const AP_ExternalControl_LossWait::Battery battery = loss_wait_battery();
    if (battery == AP_ExternalControl_LossWait::Battery::LAND) {
        do_loss_action(LossAction::LAND, "battery low");
        return;
    }
    do_wait_return(battery != AP_ExternalControl_LossWait::Battery::GOOD, false);
}

/*
  Vortex: one step of the wait. AP_ExternalControl_LossWait has the rules.
  Call it after refresh_control(): it uses the mode of that run.
 */
void AP_ExternalControl::update_loss_wait()
{
    using LossWait = AP_ExternalControl_LossWait;
    LossWait::Input in {};
    {
        WITH_SEMAPHORE(sem);
        if (!loss_wait.active()) {
            return;
        }
    }
    in.armed = hal.util->get_soft_armed();
    in.landed = !flies();
    in.sticks = pilot_moves_vehicle();
    in.battery = loss_wait_battery();

    LossWait::Step step;
    uint16_t left_s = 0;
    bool holds;
    {
        WITH_SEMAPHORE(sem);
        in.same_mode = wait_mode_agrees_locked();
        in.person = ctrl.person;
        // in GUIDED a companion that is silent does not end the wait when
        // the fence is on again
        in.in_control = ctrl.in_control && (ctrl.segment || ctrl.present);
        in.accepted = ctrl.companion_acted;
        ctrl.person = false;
        ctrl.companion_acted = false;
        // a new value of the parameter applies to this wait, from its start
        const uint16_t wait_s = LossWait::limit_wait_s(config.loss_wait_s);
        const uint32_t time_ms = now_ms();
        // the mode holds the vehicle. hold() is only for GUIDED and a segment
        holds = ctrl.wait_own_hold || ctrl.wait_again;
        in.back = ctrl.wait_own_hold && !heartbeat_expired_locked(time_ms);
        step = loss_wait.update(time_ms, in, wait_s);
        if (step == LossWait::Step::NOTHING && !in.landed) {
            left_s = loss_wait.reminder(time_ms, wait_s);
        }
    }

    switch (step) {
    case LossWait::Step::NOTHING:
        if (left_s != 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: home in %u s, select a mode", unsigned(left_s));
        }
        break;
    case LossWait::Step::ENDED:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: wait ended, no return");
        break;
    case LossWait::Step::RETURN:
        do_wait_return(false, holds);
        break;
    case LossWait::Step::BATTERY_RETURN:
        do_wait_return(true, holds);
        break;
    case LossWait::Step::BATTERY_LAND:
        do_loss_action(LossAction::LAND, "battery low", true, holds);
        break;
    }
}

void AP_ExternalControl::watch_own_hold()
{
    {
        WITH_SEMAPHORE(sem);
        if (!ctrl.own_hold) {
            ctrl.stick = false;
            return;
        }
    }
    const bool moves = pilot_moves_vehicle();
    WITH_SEMAPHORE(sem);
    if (AP_ExternalControl_LossWait::lasts(moves, ctrl.stick, ctrl.stick_ms, now_ms(), AP_ExternalControl_LossWait::STICK_MS)) {
        note_person_locked(true);
    }
}

/*
  run the watchdog.  Called from the main thread.
  Vortex F-19 (owner ruling S-122): it acts only while the companion is in
  control:
  - the DDS link or the companion heartbeat stops: the loss action, one
    time. The companion is then "lost" and not in control
  - a streaming setpoint goes stale: the vehicle holds. The companion
    stays in control and can send setpoints again. The vehicle does not
    hold when a newer target of a different source replaced the stream
  A target of the station or of a script ends the control before. Thus no
  hold and no loss action stops that target.
  In GUIDED a companion that did not show itself in this control cannot be
  lost: the station or the pilot flies the vehicle there, and the loss
  action must not stop its target. In a segment only the companion flies,
  so the loss action also acts when the companion never came.
  Vortex: a companion that is lost stays lost at the start of a segment that no
  person ordered. The loss action then acts one time for that segment, or the
  wait of the segment before it continues.

  Vortex: one more case has the loss action. The fence went off in a segment
  that has no time limit: after the time limit of the heartbeat the loss
  action ends the segment. With the action "hold" the vehicle holds already:
  only the wait before the return starts. In GUIDED the wait starts at once, and
  only if the companion flew. The other loss actions do not act there.

  Vortex: the wait also starts when the companion stops in a hold that it
  selected itself (BRAKE, LOITER, HOLD). The companion is not in control there,
  so the other loss actions do not act, and a loss of the link gives no event.

  Vortex: when the loss action does not guard the companion, a silent companion
  gives only a text (AP_ExternalControl_Silence). The heartbeat stops also with
  the DDS link, so the text needs no event of the link.
 */
void AP_ExternalControl::update()
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    run_arm_request();

    update_lock_update();

    const bool now = refresh_control();
    const bool in_flight = flies();
    watch_own_hold();

    bool lost = false;
    bool own_lost = false;
    bool fence_end = false;
    bool stale = false;
    LossAction loss_action = LossAction::HOLD;
    AP_ExternalControl_Silence::Text silence_text;
    {
        WITH_SEMAPHORE(sem);
        const bool link_lost = ctrl.link_lost_event;
        ctrl.link_lost_event = false;
        // the time must be sampled with the semaphore held so that it can
        // never be older than a timestamp written by another thread
        const uint32_t time_ms = now_ms();
        const bool can_be_lost = ctrl.segment ? config.companion_enabled : ctrl.present;
        if (!now) {
            // A stream only has to be kept up while it flies the vehicle
            ctrl.streaming = false;
            if (ctrl.fence_refuses && !ctrl.fence_end_done && config.companion_enabled &&
                AP_ExternalControl_FenceRule::segment_must_end(ctrl.segment, ctrl.segment_limit_ms != 0, time_ms - ctrl.fence_refuse_ms,
                        heartbeat_limit_ms())) {
                fence_end = true;
                ctrl.fence_end_done = true;
                loss_action = config.loss_action;
            }
            if (ctrl.fence_wait_due) {
                fence_end = loss_waits_locked();
                ctrl.fence_wait_due = false;
            }
            if (ctrl.lost && ctrl.segment_loss_due && !ctrl.reported_cutoff && config.companion_enabled &&
                heartbeat_expired_locked(time_ms)) {
                lost = true;
                ctrl.segment_loss_due = false;
                loss_action = config.loss_action;
            }
        } else if (can_be_lost && (link_lost || heartbeat_expired_locked(time_ms))) {
            lost = true;
            ctrl.lost = true;
            ctrl.person_since_loss = false;
            set_reason_locked(link_lost ? ControlReason::LINK_LOST : ControlReason::HEARTBEAT_LOST);
            ctrl.streaming = false;
            ctrl.following = false;
            loss_action = config.loss_action;
        } else if (ctrl.streaming && time_ms - ctrl.last_setpoint_ms > setpoint_limit_ms()) {
            stale = true;
            ctrl.streaming = false;
            // the vehicle is told to hold below, which ends the companion's last command
            ctrl.following = false;
            set_reason_locked(ControlReason::SETPOINT_TIMEOUT);
        }
        const AP_ExternalControl_LossWait::OwnHold own {
            .active = ctrl.own_hold,
            .in_flight = in_flight,
            .heard = ctrl.heartbeat_seen,
            .person = ctrl.person_flies,
            .done = ctrl.own_hold_lost,
        };
        const bool own_guarded = AP_ExternalControl_LossWait::guards_own_hold(own);
        if (own_guarded && heartbeat_expired_locked(time_ms)) {
            // a later change of the parameters starts no wait for this silence
            ctrl.own_hold_lost = true;
            own_lost = loss_waits_locked();
        }
        const AP_ExternalControl_Silence::Input in {
            .heard = ctrl.heartbeat_seen,
            .beat_ms = ctrl.last_heartbeat_ms,
            .armed = ctrl.was_armed,
            .guarded = (now && can_be_lost) || (own_guarded && loss_waits_locked()),
            .loss = lost || own_lost,
        };
        silence_text = silence.update(time_ms, in, heartbeat_limit_ms());
    }

    if (silence_text != AP_ExternalControl_Silence::Text::NONE) {
        send_silence_text(silence_text == AP_ExternalControl_Silence::Text::BACK);
    }

    if (fence_end) {
        start_loss_action(loss_action, LossCause::FENCE);
        return;
    }

    if (own_lost) {
        start_loss_action(LossAction::HOLD, LossCause::OWN_HOLD);
        return;
    }

    if (lost) {
        start_loss_action(loss_action, LossCause::COMPANION);
        // the companion is not in control now
        UNUSED_RESULT(refresh_control());
        return;
    }

    if (stale) {
        const OwnCall own(*this);
        if (hold()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: setpoint timeout, holding");
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: setpoint timeout, hold failed");
        }
    }

    update_loss_wait();
#else
    // the mode rule for the MAVLink link of the companion uses this state
    UNUSED_RESULT(refresh_control());
#endif
}

void AP_ExternalControl::get_status(Status &status) const
{
    const bool cutoff = rc_cutoff_active();

    WITH_SEMAPHORE(sem);
    const uint32_t time_ms = now_ms();
    status.in_control = ctrl.in_control;
    status.rc_cutoff = cutoff;
    status.mode = ctrl.mode;
    status.segment = ctrl.segment;
    status.reason = ctrl.reason;
    status.setpoint_type = ctrl.setpoint_type;
    status.last_result = ctrl.last_result;
    status.heartbeat_seen = ctrl.heartbeat_seen;
    status.setpoint_age_ms = ctrl.have_setpoint ? time_ms - ctrl.last_setpoint_ms : UINT32_MAX;
    status.heartbeat_age_ms = ctrl.heartbeat_seen ? time_ms - ctrl.last_heartbeat_ms : UINT32_MAX;
    status.accepted_count = ctrl.accepted_count;
    status.rejected_count = ctrl.rejected_count;
    status.change_count = ctrl.change_count;
    status.target_owner = ctrl.following ? TargetOwner::COMPANION :
                          ctrl.operator_flies ? TargetOwner::OTHER : TargetOwner::NONE;
    status.segment_limit_ms = ctrl.segment_limit_ms;
}

/*
  Vortex F-19 (S-90, S-105): companion control with no RC cut-off channel
  must not arm. An airframe with no RC receiver by design declares that
  with an option.
  Vortex F-19 (pre-arm fault): the receiver must also give the channel. A
  channel that the receiver does not have, or a value below the lowest
  value, is no input.
  Vortex S-150: the update lock is the first check. It applies also with
  companion control off, and with no RC by design.
  Vortex: the two time limits of the watchdog must have a good value at the
  arm, also with no RC by design. If DDS_SP_TIMEOUT is too long, the vehicle
  continues a velocity target with no stream. If DDS_HB_TIMEOUT is too long,
  it does not see soon that the companion is lost.
 */
bool AP_ExternalControl::prearm_check(char *failure_msg, uint8_t failure_msg_len) const
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    int16_t lock_s;
    if (update_lock_get(lock_s) && lock_s > 0) {
        if (lock_s == UpdateLock::HOLD) {
            hal.util->snprintf(failure_msg, failure_msg_len, "Update not complete (DDS_UPD_LOCK)");
        } else {
            hal.util->snprintf(failure_msg, failure_msg_len, "Update in progress (%d s)",
                               int(UpdateLock::used(lock_s, false)));
        }
        return false;
    }

    uint8_t channel;
    {
        WITH_SEMAPHORE(sem);
        if (!config.companion_enabled) {
            return true;
        }
        if (!AP_ExternalControl_TimeLimit::setpoint_good(config.setpoint_timeout_ms)) {
            hal.util->snprintf(failure_msg, failure_msg_len, "DDS_SP_TIMEOUT is not 1 to %d ms",
                               int(AP_ExternalControl_TimeLimit::SETPOINT_MAX_MS));
            return false;
        }
        if (!AP_ExternalControl_TimeLimit::heartbeat_good(config.heartbeat_timeout_ms)) {
            hal.util->snprintf(failure_msg, failure_msg_len, "DDS_HB_TIMEOUT is not 1 to %d ms",
                               int(AP_ExternalControl_TimeLimit::HEARTBEAT_MAX_MS));
            return false;
        }
        if (config.no_rc_by_design) {
            return true;
        }
        if (config.rc_cutoff_channel == 0) {
            hal.util->snprintf(failure_msg, failure_msg_len, "Companion cut-off not set (DDS_RC_CUT_CH)");
            return false;
        }
        if (config.rc_cutoff_channel > RC_CUTOFF_CHANNEL_MAX) {
            hal.util->snprintf(failure_msg, failure_msg_len, "DDS_RC_CUT_CH is not a channel (1 to %u)",
                               unsigned(RC_CUTOFF_CHANNEL_MAX));
            return false;
        }
        channel = config.rc_cutoff_channel;
    }
    if (rc_input_pwm(channel) < RC_CUTOFF_PWM_MIN) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Companion cut-off channel has no input");
        return false;
    }
    return true;
#else
    return true;
#endif
}

// ---------------------------------------------------------------------------
// Vortex S-150: the update lock
// ---------------------------------------------------------------------------

void AP_ExternalControl::set_update_lock_param(AP_Int16 *param)
{
    update_lock_param = param;
    update_lock_boot();
}

bool AP_ExternalControl::restart_in_flight() const
{
    return hal.util->was_watchdog_armed();
}

/*
  Vortex S-150: after a watchdog reset in flight the motors stay stopped
  until the station arms the vehicle again. A lease from before the reset
  must not refuse that arm, and no install can run in flight. It is
  cleared one time for each boot: a later lease operates as usual.
 */
void AP_ExternalControl::update_lock_boot()
{
    if (update_lock_active() && restart_in_flight()) {
        update_lock_set(0, true);
        send_update_lock_text(UpdateLockText::CLEARED);
    }
}

bool AP_ExternalControl::update_lock_get(int16_t &value_s) const
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    if (update_lock_param == nullptr) {
        return false;
    }
    value_s = update_lock_param->get();
    return true;
#else
    return false;
#endif
}

bool AP_ExternalControl::update_lock_active() const
{
    int16_t value_s;
    return update_lock_get(value_s) && value_s > 0;
}

void AP_ExternalControl::update_lock_set(int16_t value_s, bool save)
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    if (update_lock_param == nullptr) {
        return;
    }
    if (save) {
        update_lock_param->set_and_save(value_s);
    } else {
        update_lock_param->set(value_s);
    }
#endif
}

void AP_ExternalControl::send_update_lock_text(UpdateLockText text)
{
#if AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
    switch (text) {
    case UpdateLockText::EXPIRED:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Update lock expired");
        break;
    case UpdateLockText::CLEARED:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Update lock cleared");
        break;
    case UpdateLockText::REFUSED_ARMED:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Update lock refused: armed");
        break;
    }
#endif
}

/*
  Vortex S-150: count the update lease down, 1 s at a time, in RAM. A value
  that is not the value of the last count is a write: the count starts
  again from it, and the vehicle saves it. A write of the value that the
  count has now is not seen. The count then continues from the same value:
  the lease is the same. HOLD has no count.

  While the vehicle is armed a value above 0 becomes 0, in RAM and in storage.
  This is the rule for each source of a write: a link, a script or a file.
 */
void AP_ExternalControl::update_lock_update()
{
    int16_t value;
    if (!update_lock_get(value)) {
        return;
    }
    const uint32_t time_ms = now_ms();
    const bool refused = value > 0 && hal.util->get_soft_armed();

    if (!update_lock.started || value != update_lock.seen || refused) {
        // the value of the boot, or a write
        const bool write = update_lock.started;
        const int16_t lease_s = UpdateLock::used(value, refused);
        if (write || lease_s != value) {
            update_lock_set(lease_s, true);
        }
        if (refused) {
            send_update_lock_text(UpdateLockText::REFUSED_ARMED);
        } else if (write && lease_s == 0 && update_lock.seen > 0) {
            send_update_lock_text(UpdateLockText::CLEARED);
        }
        update_lock.started = true;
        update_lock.seen = lease_s;
        update_lock.step_ms = time_ms;
        return;
    }

    if (value <= 0 || value == UpdateLock::HOLD) {
        update_lock.step_ms = time_ms;
        return;
    }
    const uint32_t steps = (time_ms - update_lock.step_ms) / 1000U;
    if (steps == 0) {
        return;
    }
    update_lock.step_ms += steps * 1000U;
    const int16_t remaining_s = steps >= uint32_t(value) ? 0 : int16_t(value - int16_t(steps));
    update_lock.seen = remaining_s;
    if (remaining_s > 0) {
        update_lock_set(remaining_s, false);
        return;
    }
    // the lease expired: the next boot has no lock
    update_lock_set(0, true);
    send_update_lock_text(UpdateLockText::EXPIRED);
}

// ---------------------------------------------------------------------------
// Vortex F-19 (S-80): the front door for the companion
// ---------------------------------------------------------------------------

/*
  turn a velocity in the heading frame (x forward, y right, z down) into
  the earth frame NED. Only the yaw angle is used (EC-08): the roll and
  pitch angles of the vehicle give no vertical speed from a horizontal
  demand.
 */
Vector3f AP_ExternalControl::heading_frame_to_ned(const Vector3f &velocity_frd_ms, float yaw_rad)
{
    const float cos_yaw = cosf(yaw_rad);
    const float sin_yaw = sinf(yaw_rad);
    return Vector3f(velocity_frd_ms.x * cos_yaw - velocity_frd_ms.y * sin_yaw,
                    velocity_frd_ms.x * sin_yaw + velocity_frd_ms.y * cos_yaw,
                    velocity_frd_ms.z);
}

// the limits of the vehicle, or no limits
AP_ExternalControl::Limits AP_ExternalControl::vehicle_limits() const
{
    Limits limits {};
    limits.altitude_floor = true;
    UNUSED_RESULT(get_limits(limits));
    return limits;
}

/*
  Vortex F-19 (S-122): the control check of a setpoint or of a flight
  command. CUT_OFF while the RC cut-off is on. NOT_READY while the
  companion is not in control: not armed, not in GUIDED or its segment, a
  NAV_SCRIPT_TIME item (in_external_control_mode() is false there), no fence
  that limits the distance, a target of the operator, or the companion was
  lost. The caller records a refusal.
 */
AP_ExternalControl::Result AP_ExternalControl::control_check()
{
    if (refresh_control()) {
        return Result::ACCEPTED;
    }
    note_fence_refusal();
    return rc_cutoff_active() ? Result::CUT_OFF : Result::NOT_READY;
}

/*
  work out why the vehicle refused a setpoint
 */
AP_ExternalControl::Result AP_ExternalControl::refusal_reason() const
{
    return in_control() ? Result::DENIED : Result::NOT_READY;
}

/*
  Vortex F-19 (script item fault, S-116): in a NAV_SCRIPT_TIME item of a
  mission a Lua script flies the vehicle. While the vehicle is armed that
  is the control of the script, not of the companion.
 */
bool AP_ExternalControl::script_has_control() const
{
    return hal.util->get_soft_armed() && in_script_control();
}

// record the result of a setpoint and return it
AP_ExternalControl::Result AP_ExternalControl::finish(Result result, SetpointType type, bool streaming)
{
    if (result == Result::ACCEPTED) {
        note_setpoint(type, streaming);
    } else {
        note_rejected(result);
    }
    return result;
}

/*
  the altitude floor of the companion (S-102). It is not a fence and it
  does not act on the pilot. INVALID below the floor. NOT_READY if the
  height is not known: that is a state, it is not bad data. A height above
  the terrain is compared with the floor as it is.
 */
AP_ExternalControl::Result AP_ExternalControl::check_altitude_floor(const Location &loc, const Limits &limits) const
{
    float alt_min_m;
    {
        WITH_SEMAPHORE(sem);
        alt_min_m = config.alt_min_m;
    }
    if (!limits.altitude_floor || is_negative(alt_min_m)) {
        return Result::ACCEPTED;
    }
    float height_m;
    if (loc.get_alt_frame() == Location::AltFrame::ABOVE_TERRAIN) {
        height_m = loc.alt * 0.01f;
    } else if (!height_above_home_m(loc, height_m)) {
        return Result::NOT_READY;
    }
    return height_m < alt_min_m ? Result::INVALID : Result::ACCEPTED;
}

/*
  the checks of a position target (EC-07, EC-14): the altitude floor of
  the companion, and each fence that is on, for each vehicle.
 */
AP_ExternalControl::Result AP_ExternalControl::check_position_target(const Location &loc, const Limits &limits) const
{
    const Result floor = check_altitude_floor(loc, limits);
    if (floor != Result::ACCEPTED) {
        return floor;
    }
    if (!inside_fence(loc)) {
        return refusal_reason();
    }
    return Result::ACCEPTED;
}

// true if a velocity is inside the speed limits of the vehicle (EC-14)
bool AP_ExternalControl::velocity_within(const Vector3f &velocity_ned_ms, const Limits &limits)
{
    if (is_positive(limits.speed_ne_ms) && velocity_ned_ms.xy().length() > limits.speed_ne_ms * LIMIT_TOLERANCE) {
        return false;
    }
    if (is_positive(limits.speed_up_ms) && -velocity_ned_ms.z > limits.speed_up_ms * LIMIT_TOLERANCE) {
        return false;
    }
    if (is_positive(limits.speed_down_ms) && velocity_ned_ms.z > limits.speed_down_ms * LIMIT_TOLERANCE) {
        return false;
    }
    return true;
}

/*
  the value checks and the limits of a velocity in the earth frame. NaN
  for the yaw rate means "do not control yaw"
 */
bool AP_ExternalControl::velocity_valid(const Vector3f &velocity_ned_ms, float yaw_rate_rads, const Limits &limits)
{
    if (!within(velocity_ned_ms.x, velocity_ned_ms.y, velocity_ned_ms.z, SETPOINT_MAX_VELOCITY_MS) ||
        (!isnan(yaw_rate_rads) && !within(yaw_rate_rads, SETPOINT_MAX_RATE_RADS))) {
        return false;
    }
    return velocity_within(velocity_ned_ms, limits);
}

/*
  the result of a setpoint or a request that the request check refused.
  It is recorded. The control check does not run: the result is why
 */
AP_ExternalControl::Result AP_ExternalControl::companion_malformed(Result why)
{
    note_rejected(why);
    return why;
}

/*
  Vortex F-19: in each setpoint function the value checks and the limits
  of the vehicle come before the control check. A setpoint that fails
  them goes to companion_malformed(). The checks that come from the state
  of the vehicle (an unknown origin or home, the fence, on the ground)
  stay after the control check.
 */
AP_ExternalControl::Result AP_ExternalControl::companion_trajectory(const TrajectorySetpoint &setpoint)
{
    TrajectorySetpoint sp = setpoint;
    SetpointType type = SetpointType::TRAJECTORY;
    if (sp.use_position && !sp.use_velocity && !sp.use_acceleration) {
        type = SetpointType::LOCAL_POSITION;
    } else if (!sp.use_position && sp.use_velocity && !sp.use_acceleration) {
        type = SetpointType::VELOCITY;
    } else if (!sp.use_position && !sp.use_velocity) {
        type = SetpointType::ACCELERATION;
    }
    // a bare position is a go-to target, everything else must be refreshed
    const bool streaming = sp.use_velocity || sp.use_acceleration;

    // the value checks: something is commanded, and each commanded value
    // is finite and not absurd
    bool valid = sp.use_position || sp.use_velocity || sp.use_acceleration;
    if (sp.use_position) {
        valid = valid && within(sp.position_ned_m.x, sp.position_ned_m.y, sp.position_ned_m.z, SETPOINT_MAX_POSITION_M);
    }
    if (sp.use_velocity) {
        valid = valid && within(sp.velocity_ned_ms.x, sp.velocity_ned_ms.y, sp.velocity_ned_ms.z, SETPOINT_MAX_VELOCITY_MS);
    }
    if (sp.use_acceleration) {
        valid = valid && within(sp.acceleration_ned_mss.x, sp.acceleration_ned_mss.y, sp.acceleration_ned_mss.z, SETPOINT_MAX_ACCELERATION_MSS);
    }
    if (sp.use_yaw) {
        // the caller can add a quarter turn for a frame change
        valid = valid && within(sp.yaw_rad, SETPOINT_MAX_ANGLE_RAD + M_PI);
    }
    if (sp.use_yaw_rate) {
        valid = valid && within(sp.yaw_rate_rads, SETPOINT_MAX_RATE_RADS);
    }
    if (!valid) {
        return companion_malformed();
    }
    // the vehicle gets no value that is not commanded
    if (!sp.use_position) {
        sp.position_ned_m.zero();
    }
    if (!sp.use_velocity) {
        sp.velocity_ned_ms.zero();
    }
    if (!sp.use_acceleration) {
        sp.acceleration_ned_mss.zero();
    }
    sp.yaw_rad = sp.use_yaw ? wrap_PI(sp.yaw_rad) : 0.0f;
    if (!sp.use_yaw_rate) {
        sp.yaw_rate_rads = 0.0f;
    }

    // the limits of the vehicle (EC-14)
    const Limits limits = vehicle_limits();
    if (sp.use_velocity && !velocity_within(sp.velocity_ned_ms, limits)) {
        return companion_malformed();
    }
    if (sp.use_acceleration) {
        if (is_positive(limits.accel_ne_mss) && sp.acceleration_ned_mss.xy().length() > limits.accel_ne_mss * LIMIT_TOLERANCE) {
            return companion_malformed();
        }
        if (is_positive(limits.accel_d_mss) && fabsf(sp.acceleration_ned_mss.z) > limits.accel_d_mss * LIMIT_TOLERANCE) {
            return companion_malformed();
        }
    }

    // a position target below the altitude floor. When the origin or the
    // height is not known, the check after the control check gives NOT_READY
    Location loc;
    const bool have_loc = sp.use_position && local_position_to_location(sp.position_ned_m, loc);
    if (have_loc && check_altitude_floor(loc, limits) == Result::INVALID) {
        return companion_malformed();
    }

    const Result control = control_check();
    if (control != Result::ACCEPTED) {
        note_rejected(control);
        return control;
    }

    // a position target: the altitude floor and the fence
    if (sp.use_position) {
        if (!have_loc) {
            return finish(refusal_reason(), type, streaming);
        }
        const Result target = check_position_target(loc, limits);
        if (target != Result::ACCEPTED) {
            return finish(target, type, streaming);
        }
    }

    const OwnCall own(*this);
    if (!set_trajectory(sp)) {
        return finish(refusal_reason(), type, streaming);
    }
    return finish(Result::ACCEPTED, type, streaming);
}

AP_ExternalControl::Result AP_ExternalControl::companion_global_position(const Location &loc)
{
    const SetpointType type = SetpointType::GLOBAL_POSITION;
    // Vortex F-19 (target fault): latitude, longitude and altitude all
    // zero is a location that is not initialised. It is malformed
    if (!loc.check_latlng() || !loc.initialised()) {
        return companion_malformed();
    }
    // below the altitude floor. An unknown height of home gives NOT_READY
    // after the control check
    const Limits limits = vehicle_limits();
    if (check_altitude_floor(loc, limits) == Result::INVALID) {
        return companion_malformed();
    }
    const Result control = control_check();
    if (control != Result::ACCEPTED) {
        note_rejected(control);
        return control;
    }
    const Result target = check_position_target(loc, limits);
    if (target != Result::ACCEPTED) {
        return finish(target, type, false);
    }
    const OwnCall own(*this);
    if (!set_global_position(loc)) {
        return finish(refusal_reason(), type, false);
    }
    return finish(Result::ACCEPTED, type, false);
}

// the common part of the velocity setpoints. The caller made the value
// checks and the control check
AP_ExternalControl::Result AP_ExternalControl::velocity_setpoint(const Vector3f &velocity_ned_ms, float yaw_rate_rads)
{
    const SetpointType type = SetpointType::VELOCITY;
    const OwnCall own(*this);
    if (!set_linear_velocity_and_yaw_rate(velocity_ned_ms, yaw_rate_rads)) {
        return finish(refusal_reason(), type, true);
    }
    return finish(Result::ACCEPTED, type, true);
}

AP_ExternalControl::Result AP_ExternalControl::companion_velocity(const Vector3f &velocity_ned_ms, float yaw_rate_rads)
{
    if (!velocity_valid(velocity_ned_ms, yaw_rate_rads, vehicle_limits())) {
        return companion_malformed();
    }
    const Result control = control_check();
    if (control != Result::ACCEPTED) {
        note_rejected(control);
        return control;
    }
    return velocity_setpoint(velocity_ned_ms, yaw_rate_rads);
}

AP_ExternalControl::Result AP_ExternalControl::companion_body_velocity(const Vector3f &velocity_frd_ms, float yaw_rate_rads)
{
    // the value checks use the velocity in the earth frame. When the yaw
    // angle is not known they use the velocity as it is, and the vehicle
    // refuses after the control check (NOT_READY). A value that is not
    // finite stays not finite in the turn
    float yaw_rad;
    const bool have_yaw = get_yaw_rad(yaw_rad);
    const Vector3f velocity_ned_ms = have_yaw ? heading_frame_to_ned(velocity_frd_ms, yaw_rad) : velocity_frd_ms;
    if (!velocity_valid(velocity_ned_ms, yaw_rate_rads, vehicle_limits())) {
        return companion_malformed();
    }
    const Result control = control_check();
    if (control != Result::ACCEPTED) {
        note_rejected(control);
        return control;
    }
    if (!have_yaw) {
        return finish(refusal_reason(), SetpointType::VELOCITY, true);
    }
    return velocity_setpoint(velocity_ned_ms, yaw_rate_rads);
}

AP_ExternalControl::Result AP_ExternalControl::companion_airspeed(float airspeed_ms)
{
    const SetpointType type = SetpointType::AIRSPEED;
    if (!within(airspeed_ms, SETPOINT_MAX_VELOCITY_MS)) {
        return companion_malformed();
    }
    const Result control = control_check();
    if (control != Result::ACCEPTED) {
        note_rejected(control);
        return control;
    }
    if (!set_airspeed(airspeed_ms)) {
        return finish(refusal_reason(), type, false);
    }
    return finish(Result::ACCEPTED, type, false);
}

AP_ExternalControl::Result AP_ExternalControl::companion_attitude(const AttitudeSetpoint &setpoint)
{
    AttitudeSetpoint sp = setpoint;
    const SetpointType type = sp.use_body_rates ? SetpointType::BODY_RATE : SetpointType::ATTITUDE;

    // the value checks
    bool valid = within(sp.body_rates_rads.x, sp.body_rates_rads.y, sp.body_rates_rads.z, SETPOINT_MAX_RATE_RADS);
    if (!sp.use_body_rates) {
        valid = valid && isfinite(sp.attitude.q1) && isfinite(sp.attitude.q2) && isfinite(sp.attitude.q3) && isfinite(sp.attitude.q4);
        if (valid) {
            // reject anything that is clearly not a rotation, tidy up the rest
            const float length = sp.attitude.length();
            valid = length >= 0.9f && length <= 1.1f;
        }
        if (valid) {
            sp.attitude.normalize();
        }
    }
    if (sp.use_thrust) {
        valid = valid && isfinite(sp.thrust) && sp.thrust >= 0.0f && sp.thrust <= 1.0f;
    } else {
        valid = valid && within(sp.climb_rate_ms, SETPOINT_MAX_VELOCITY_MS);
    }
    if (!valid) {
        return companion_malformed();
    }
    // the vehicle gets no value that is not commanded
    if (sp.use_thrust) {
        sp.climb_rate_ms = 0.0f;
    } else {
        sp.thrust = 0.0f;
    }

    // the envelope of the vehicle (EC-09)
    const Limits limits = vehicle_limits();
    if (!sp.use_body_rates && is_positive(limits.lean_max_rad)) {
        float roll_rad, pitch_rad, yaw_rad;
        sp.attitude.to_euler(roll_rad, pitch_rad, yaw_rad);
        const float tilt_rad = acosf(constrain_float(cosf(roll_rad) * cosf(pitch_rad), -1.0f, 1.0f));
        if (tilt_rad > limits.lean_max_rad * LIMIT_TOLERANCE) {
            return companion_malformed();
        }
    }
    for (uint8_t i = 0; i < 3; i++) {
        if (is_positive(limits.rate_max_rads[i]) && fabsf(sp.body_rates_rads[i]) > limits.rate_max_rads[i] * LIMIT_TOLERANCE) {
            return companion_malformed();
        }
    }
    if (sp.use_thrust) {
        if (is_positive(limits.thrust_max) && (sp.thrust < limits.thrust_min || sp.thrust > limits.thrust_max)) {
            return companion_malformed();
        }
    } else {
        if (is_positive(limits.speed_up_ms) && sp.climb_rate_ms > limits.speed_up_ms * LIMIT_TOLERANCE) {
            return companion_malformed();
        }
        if (is_positive(limits.speed_down_ms) && -sp.climb_rate_ms > limits.speed_down_ms * LIMIT_TOLERANCE) {
            return companion_malformed();
        }
    }

    const Result control = control_check();
    if (control != Result::ACCEPTED) {
        note_rejected(control);
        return control;
    }

    // a vehicle on the ground goes into the air only with the takeoff command
    if (is_positive(limits.lean_max_rad) && landed()) {
        return finish(Result::NOT_READY, type, true);
    }

    const OwnCall own(*this);
    if (!set_attitude(sp)) {
        return finish(refusal_reason(), type, true);
    }
    return finish(Result::ACCEPTED, type, true);
}

/*
  Vortex F-19 (owner ruling 2026-12-23): the companion selects a mode with
  the mode rule: CUT_OFF while the RC cut-off is on, DENIED for each mode
  that the rule refuses.
 */
AP_ExternalControl::Result AP_ExternalControl::companion_set_mode(uint8_t mode)
{
    Result result = Result::ACCEPTED;
    if (sample_cutoff()) {
        result = Result::CUT_OFF;
    } else if (!companion_mode_allowed(mode)) {
        result = Result::DENIED;
    } else if (!set_vehicle_mode(mode)) {
        result = Result::DENIED;
    }
    if (result != Result::ACCEPTED) {
        note_rejected(result);
        return result;
    }
    // an end of control gets the reason COMPANION_MODE_CHANGE
    UNUSED_RESULT(refresh_control());
    return result;
}

/*
  Vortex F-19 (EC-02): the takeoff command. The vehicle must be armed, on
  the ground and in the guided mode itself (the station armed it there).
  The caller made the control check. The end point of the takeoff must be
  inside the fence. The vehicle gives that point: the takeoff height can be
  above home, above the ground or above the vehicle.
 */
AP_ExternalControl::Result AP_ExternalControl::takeoff_command(float alt_m)
{
    uint8_t mode;
    uint8_t guided_mode;
    ModeReason mode_reason;
    if (!get_vehicle_mode(mode, mode_reason) || !companion_mode(guided_mode) || mode != guided_mode) {
        return Result::NOT_READY;
    }
    if (!landed()) {
        return Result::DENIED;
    }
    Location loc;
    if (!takeoff_target(alt_m, loc)) {
        return Result::DENIED;
    }
    if (!inside_fence(loc)) {
        return Result::DENIED;
    }
    const OwnCall own(*this);
    if (!start_takeoff(alt_m)) {
        return Result::DENIED;
    }
    return Result::ACCEPTED;
}

AP_ExternalControl::Result AP_ExternalControl::companion_command(Command command, float param)
{
    // the request check comes first
    Result request = Result::ACCEPTED;
    switch (command) {
    case Command::HOLD:
    case Command::LAND:
    case Command::RTL:
    case Command::END_SEGMENT:
        break;
    case Command::TAKEOFF:
        if (!isfinite(param) || !is_positive(param) || param > SETPOINT_MAX_POSITION_M) {
            request = Result::INVALID;
        }
        break;
    default:
        request = Result::UNSUPPORTED;
        break;
    }
    if (!isfinite(param)) {
        request = Result::INVALID;
    }
    if (request != Result::ACCEPTED) {
        return companion_malformed(request);
    }

    Result result = Result::ACCEPTED;
    switch (command) {
    case Command::LAND:
    case Command::RTL:
        // Vortex F-19 (S-124): a safety mode, with the mode rule
        if (sample_cutoff()) {
            result = Result::CUT_OFF;
        } else if (!companion_mode_class_allowed(true)) {
            result = Result::DENIED;
        } else if (command == Command::LAND) {
            result = land(ModeReason::DDS_COMMAND) ? Result::ACCEPTED : Result::DENIED;
        } else {
            result = return_to_launch(param >= 0.5f, ModeReason::DDS_COMMAND) ? Result::ACCEPTED : Result::DENIED;
        }
        if (result == Result::ACCEPTED) {
            // an end of control gets the reason COMPANION_MODE_CHANGE
            UNUSED_RESULT(refresh_control());
        }
        break;

    default:
        // Vortex F-19 (S-122): the commands that fly the vehicle need control
        result = control_check();
        if (command == Command::HOLD && result == Result::NOT_READY && only_fence_refuses()) {
            // Vortex: a hold lowers the risk. It needs no fence, as LAND and RTL
            result = Result::ACCEPTED;
        }
        if (result != Result::ACCEPTED) {
            break;
        }
        if (command == Command::HOLD) {
            const OwnCall own(*this);
            result = hold() ? Result::ACCEPTED : Result::DENIED;
        } else if (command == Command::TAKEOFF) {
            result = takeoff_command(param);
        } else if (command == Command::END_SEGMENT) {
            // Vortex F-19, F-22 (S-106): the vehicle ends the segment at
            // its next mission update. No segment: a state. On the ground the
            // companion does not start an item that can lift the vehicle
            if (in_companion_segment() && mission_on_ground() && segment_end_can_lift()) {
                result = Result::DENIED;
            } else {
                result = end_segment() ? Result::ACCEPTED : Result::NOT_READY;
            }
        } else {
            result = Result::UNSUPPORTED;
        }
        break;
    }

    if (result != Result::ACCEPTED) {
        note_rejected(result);
    } else if (command == Command::HOLD || command == Command::TAKEOFF) {
        // A hold is a state, not a setpoint that has to be refreshed. The
        // climb of a takeoff is the companion's doing, so the vehicle
        // stops it when the RC cut-off comes
        note_setpoint(SetpointType::NONE, false);
    }
    return result;
}

/*
  Vortex F-19 (script item fault, S-116, S-122): the check of a companion
  command that does not fly the vehicle (home, fence, servo). CUT_OFF
  while the RC cut-off is on. NOT_READY while a script item has the
  control.
 */
AP_ExternalControl::Result AP_ExternalControl::companion_command_check()
{
    Result result = Result::ACCEPTED;
    if (sample_cutoff()) {
        result = Result::CUT_OFF;
    } else if (script_has_control()) {
        result = Result::NOT_READY;
    }
    if (result != Result::ACCEPTED) {
        note_rejected(result);
    }
    return result;
}

namespace AP
{

AP_ExternalControl *externalcontrol()
{
    return AP_ExternalControl::get_singleton();
}

};

#endif // AP_EXTERNAL_CONTROL_ENABLED
