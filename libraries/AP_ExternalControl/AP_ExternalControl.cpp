#include "AP_ExternalControl.h"

#if AP_EXTERNAL_CONTROL_ENABLED

#include <AC_Fence/AC_Fence.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle.h>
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

// how long a thread waits for the main thread to carry out its arming request
static constexpr uint32_t ARM_REQUEST_TIMEOUT_MS = 5000;

// Vortex F-19 (S-81): BAD_DATA_COUNT bad-data results in this time set the latch
static constexpr uint32_t BAD_DATA_WINDOW_MS = 5000;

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
  Vortex F-19 (S-81, decision Q-5): the mode reasons of a failsafe action
  of the vehicle. A mode request with one of them sets the trust latch.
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
        return true;
    default:
        break;
    }
    return false;
}

/*
  the mode reasons of the pilot and of the ground station. Returns the
  authority reason for the release, NONE for each other mode reason.
 */
static AP_ExternalControl::AuthorityReason pilot_or_gcs_reason(const ModeReason reason)
{
    switch (reason) {
    case ModeReason::RC_COMMAND:
    case ModeReason::AUX_FUNCTION:
    case ModeReason::THROTTLE_LAND_ESCAPE:
        return AP_ExternalControl::AuthorityReason::PILOT_MODE_CHANGE;
    case ModeReason::GCS_COMMAND:
        return AP_ExternalControl::AuthorityReason::GCS_MODE_CHANGE;
    default:
        break;
    }
    return AP_ExternalControl::AuthorityReason::NONE;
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

    // authority may have been taken away since the request was made:
    // companion_arm() makes the authority check again
    const bool result = companion_arm(arm_vehicle) == Result::ACCEPTED;

    // Vortex F-19 (EC-16): the other thread can abandon this request and
    // queue a new one while the main thread arms. The result is only for
    // the request with the same number.
    WITH_SEMAPHORE(sem);
    if (arm_request.pending && arm_request.id == id) {
        arm_request.result = result;
        arm_request.done = true;
    }
}

/*
  Vortex F-19: arm or disarm for the companion. Main thread only.
  The arm has all the arming checks and the method DDS, so the cloud
  arming lock applies. The disarm is accepted only on the ground.
  The authority must exist already: this call never takes it.
 */
AP_ExternalControl::Result AP_ExternalControl::companion_arm(bool arm_vehicle)
{
    Result result = check_held_authority();
    if (result == Result::ACCEPTED) {
        if (arm_vehicle) {
            if (!arm(AP_Arming::Method::DDS, true)) {
                result = Result::DENIED;
            }
        } else if (!landed()) {
            result = Result::DENIED;
        } else if (!disarm(AP_Arming::Method::DDS, true)) {
            result = Result::DENIED;
        }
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
    bool on = false;
    // with no channel there is no cut-off
    bool off = channel == 0;
    if (channel != 0) {
        const uint16_t pwm = rc_input_pwm(channel);
        on = pwm >= RC_CUTOFF_PWM_HIGH;
        off = pwm >= RC_CUTOFF_PWM_MIN && pwm <= RC_CUTOFF_PWM_LOW && rc_input_valid();
    }

    WITH_SEMAPHORE(sem);
    if (on) {
        auth.cutoff = true;
    } else if (off) {
        auth.cutoff = false;
    }
    return auth.cutoff;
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
        cutoff = auth.cutoff;
    }
    if (channel == 0) {
        return false;
    }
    return cutoff || rc_input_pwm(channel) >= RC_CUTOFF_PWM_HIGH;
}

/*
  Vortex F-18, F-19 (S-80, S-81, S-101): true while the companion must
  not act on the vehicle through any link: the RC cut-off is on, or a
  trust latch is set.
 */
bool AP_ExternalControl::companion_locked_out() const
{
    if (rc_cutoff_active()) {
        return true;
    }
    WITH_SEMAPHORE(sem);
    return auth.latch_reason != LatchReason::NONE;
}

bool AP_ExternalControl::companion_flight_allowed() const
{
    return has_authority() && !companion_locked_out();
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

bool AP_ExternalControl::get_last_disarm_method(AP_Arming::Method &method) const
{
    const AP_Arming *arming = AP_Arming::get_singleton();
    if (arming == nullptr) {
        return false;
    }
    method = arming->last_disarm_method();
    return true;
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

bool AP_ExternalControl::crash_event_count(uint32_t &count) const
{
#if HAL_GCS_ENABLED
    uint8_t cause;
    uint32_t time_boot_ms;
    if (!gcs().vortex_crash_last(count, cause, time_boot_ms)) {
        // no crash event since the boot
        count = 0;
    }
    return true;
#else
    return false;
#endif
}

bool AP_ExternalControl::set_vehicle_mode(uint8_t mode)
{
    AP_Vehicle *vehicle = AP::vehicle();
    if (vehicle == nullptr) {
        return false;
    }
    return vehicle->set_mode(mode, ModeReason::DDS_COMMAND);
}

bool AP_ExternalControl::start_takeoff(float alt_m)
{
    AP_Vehicle *vehicle = AP::vehicle();
    if (vehicle == nullptr) {
        return false;
    }
    return vehicle->start_takeoff(alt_m);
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
    // without an origin the offset would be taken from latitude and longitude zero
    Location origin;
    if (!AP::ahrs().get_origin(origin)) {
        return false;
    }
    loc = Location::from_ekf_offset_NED_m(position_ned_m, Location::AltFrame::ABOVE_ORIGIN);
    return true;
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
  act on a disarm and on an arm. Main thread only.

  A disarm by the pilot or the ground station takes authority away, so the
  companion can never undo it on its own: an arm request it queued before
  the disarm is refused, and it has to ask for authority again.

  Vortex F-19 (EC-13): only the companion's own disarm and the disarm
  after a landing leave authority alone. Each other disarm (a failsafe, a
  crash, a script) takes it away.

  Vortex F-19 (S-81, S-103): the disarm ends each latch but the crash
  latch. A crash-check disarm or a parachute release sets the crash latch.
  The crash latch ends at the next arm. The companion cannot arm while a
  latch is set, so that arm is the arm of a person.
 */
void AP_ExternalControl::check_disarm()
{
    const bool armed = hal.util->get_soft_armed();
    const bool just_disarmed = was_armed && !armed;
    const bool just_armed = !was_armed && armed;
    was_armed = armed;
    if (!just_disarmed && !just_armed) {
        return;
    }

    LatchReason latch;
    {
        WITH_SEMAPHORE(sem);
        latch = auth.latch_reason;
        // the bad-data count is for one armed time
        auth.bad_count = 0;
    }

    if (just_armed) {
        if (latch == LatchReason::CRASH) {
            clear_latch();
        }
        return;
    }

    AP_Arming::Method method = AP_Arming::Method::UNKNOWN;
    const bool have_method = get_last_disarm_method(method);

    if (latch != LatchReason::NONE && latch != LatchReason::CRASH) {
        clear_latch();
    }
    if (have_method && (method == AP_Arming::Method::CRASH || method == AP_Arming::Method::PARACHUTE_RELEASE)) {
        set_latch(LatchReason::CRASH);
    }

    if (!has_authority()) {
        return;
    }
    AuthorityReason reason = AuthorityReason::AUTOPILOT_DISARM;
    if (have_method) {
        switch (method) {
        case AP_Arming::Method::DDS:
        case AP_Arming::Method::LANDED:
        case AP_Arming::Method::DISARMDELAY:
        case AP_Arming::Method::AUTOLANDED:
            // the companion's own disarm, or the end of a landing
            return;
        case AP_Arming::Method::RUDDER:
        case AP_Arming::Method::AUXSWITCH:
            reason = AuthorityReason::PILOT_DISARM;
            break;
        case AP_Arming::Method::MAVLINK:
            reason = AuthorityReason::GCS_DISARM;
            break;
        default:
            break;
        }
    }
    release_authority(reason);
}

// change the authority state, must be called with the semaphore held
void AP_ExternalControl::set_state(AuthorityState new_state, AuthorityReason new_reason)
{
    if (auth.state != new_state) {
        auth.change_count++;
    }
    auth.state = new_state;
    auth.reason = new_reason;
}

/*
  set the trust latch, must be called with the semaphore held. Returns
  true if this call set it. A latch that is set stays. Only CRASH
  replaces a different reason, because it ends later than the others.
 */
bool AP_ExternalControl::set_latch_locked(LatchReason reason)
{
    if (reason == LatchReason::NONE || auth.latch_reason == reason) {
        return false;
    }
    if (auth.latch_reason != LatchReason::NONE && reason != LatchReason::CRASH) {
        return false;
    }
    auth.latch_reason = reason;
    // the control status goes to the companion at once
    auth.change_count++;
    auth.latch_report = true;
    return true;
}

void AP_ExternalControl::set_latch(LatchReason reason)
{
    {
        WITH_SEMAPHORE(sem);
        UNUSED_RESULT(set_latch_locked(reason));
    }
    report_latch();
}

// send one text for a new latch
void AP_ExternalControl::report_latch()
{
    LatchReason reason;
    {
        WITH_SEMAPHORE(sem);
        if (!auth.latch_report) {
            return;
        }
        auth.latch_report = false;
        reason = auth.latch_reason;
    }
    if (reason == LatchReason::CRASH) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: companion locked out until next arm (%u)", unsigned(reason));
    } else if (reason != LatchReason::NONE) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: companion locked out until disarm (%u)", unsigned(reason));
    }
}

void AP_ExternalControl::clear_latch()
{
    {
        WITH_SEMAPHORE(sem);
        if (auth.latch_reason == LatchReason::NONE) {
            return;
        }
        auth.latch_reason = LatchReason::NONE;
        auth.latch_report = false;
        auth.change_count++;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ExtCtrl: companion lock cleared");
}

/*
  make the random part of the session numbers. It is made one time, and
  not with the semaphore held: the random source can take time.
 */
void AP_ExternalControl::ensure_nonce()
{
    {
        WITH_SEMAPHORE(sem);
        if (auth.have_nonce) {
            return;
        }
    }
    uint16_t nonce = 0;
    if (!hal.util->get_random_vals((uint8_t *)&nonce, sizeof(nonce))) {
        nonce = get_random16() ^ uint16_t(AP_HAL::micros());
    }
    WITH_SEMAPHORE(sem);
    if (!auth.have_nonce) {
        auth.boot_nonce = nonce;
        auth.have_nonce = true;
    }
}

/*
  Vortex F-19: make a new session number. Must be called with the
  semaphore held. The number is never zero. The heartbeat watchdog starts
  again: a heartbeat with an old session number does not count.
  The number protects against a failure (a companion process that starts
  again and continues to send heartbeats). It does not protect against
  bad intent: the number is also in the control status.
 */
void AP_ExternalControl::new_session_locked()
{
    auth.grant_count++;
    if (auth.grant_count == 0) {
        auth.grant_count = 1;
    }
    auth.session = (uint32_t(auth.boot_nonce) << 16) | auth.grant_count;
    auth.heartbeat_seen = false;
    auth.have_counter = false;
    // the heartbeat watchdog runs from the moment authority is granted
    auth.last_heartbeat_ms = now_ms();
}

// give the companion authority
void AP_ExternalControl::grant()
{
    // authority applies from the flight mode the vehicle is in now.  Mode
    // changes from before this moment must not count against the companion.
    sync_mode();
    ensure_nonce();

    WITH_SEMAPHORE(sem);
    set_state(AuthorityState::ACTIVE, AuthorityReason::GRANTED);
    auth.streaming = false;
    auth.have_setpoint = false;
    auth.following = false;
    auth.setpoint_type = SetpointType::NONE;
    auth.pilot_request = false;
    new_session_locked();
}

// remember the current flight mode as the one authority applies to
void AP_ExternalControl::sync_mode()
{
    uint8_t mode;
    ModeReason mode_reason;
    const bool have_mode = get_vehicle_mode(mode, mode_reason);

    WITH_SEMAPHORE(sem);
    auth.have_last_mode = have_mode;
    if (have_mode) {
        auth.last_mode = mode;
        auth.last_mode_reason = mode_reason;
    }
}

void AP_ExternalControl::companion_changed_mode()
{
    // Only a mode the companion asked for becomes the new baseline.  If its
    // command was refused, the mode in force may be one the pilot or the
    // ground station has just set, and that change still has to be seen.
    uint8_t mode;
    ModeReason mode_reason;
    if (get_vehicle_mode(mode, mode_reason) && mode_reason == ModeReason::DDS_COMMAND) {
        sync_mode();
    }
}

/*
  Vortex F-19: the vehicle calls this at the start of each request for a
  flight mode. Any thread. It only records the request:
  - A failsafe reason while the vehicle is armed sets the trust latch at
    once (S-81), with or without authority, also when the new mode is the
    guided mode and when the request fails later.
  - A reason of the pilot or of the ground station is recorded, so that
    the authority goes also when the request fails or asks for the guided
    mode (EC-12). It sets no latch.
  It must not call the vehicle: it runs inside the mode change.
 */
void AP_ExternalControl::note_mode_request(ModeReason reason)
{
    if (is_failsafe_reason(reason)) {
        if (!hal.util->get_soft_armed()) {
            return;
        }
        WITH_SEMAPHORE(sem);
        UNUSED_RESULT(set_latch_locked(LatchReason::FAILSAFE));
        auth.failsafe_event = true;
        return;
    }
    const AuthorityReason authority_reason = pilot_or_gcs_reason(reason);
    if (authority_reason == AuthorityReason::NONE) {
        return;
    }
    WITH_SEMAPHORE(sem);
    if (auth.state != AuthorityState::RELEASED) {
        auth.pilot_request = true;
        auth.pilot_request_reason = authority_reason;
    }
}

// Vortex F-19 (S-81): the link to the companion stopped. Any thread.
void AP_ExternalControl::note_link_lost()
{
    WITH_SEMAPHORE(sem);
    auth.link_lost_event = true;
}

/*
  take authority away if somebody other than the companion has changed
  the flight mode since the last look.  Returns false if there is no
  vehicle to look at.
 */
bool AP_ExternalControl::check_mode_change()
{
    uint8_t mode;
    ModeReason mode_reason;
    if (!get_vehicle_mode(mode, mode_reason)) {
        return false;
    }

    // A different reason for the same mode is also a change: the mode was
    // left and entered again between two looks.
    bool mode_changed;
    bool held;
    bool failsafe_event;
    bool pilot_request;
    AuthorityReason pilot_request_reason;
    {
        WITH_SEMAPHORE(sem);
        mode_changed = auth.have_last_mode && (mode != auth.last_mode || mode_reason != auth.last_mode_reason);
        auth.last_mode = mode;
        auth.last_mode_reason = mode_reason;
        auth.have_last_mode = true;
        held = auth.state != AuthorityState::RELEASED;
        failsafe_event = auth.failsafe_event;
        auth.failsafe_event = false;
        pilot_request = auth.pilot_request;
        pilot_request_reason = auth.pilot_request_reason;
        auth.pilot_request = false;
    }

    // Vortex F-19 (S-81, EC-07): a failsafe action. note_mode_request() set
    // the latch already. A vehicle with no call of note_mode_request() gets
    // the latch here, from the reason of the new mode.
    if (mode_changed && is_failsafe_reason(mode_reason) && hal.util->get_soft_armed()) {
        failsafe_event = true;
    }
    if (failsafe_event) {
        if (hal.util->get_soft_armed()) {
            set_latch(LatchReason::FAILSAFE);
        } else {
            report_latch();
        }
        // the failsafe has the vehicle: no hold, also in the guided mode
        release(AuthorityReason::FAILSAFE_MODE_CHANGE, false);
        return true;
    }

    if (!held) {
        return true;
    }

    // Vortex F-19 (EC-12): a mode request of the pilot or of the ground
    // station takes authority away, also when the request failed and when
    // the mode is the guided mode. It sets no latch (C-5).
    if (pilot_request) {
        release_authority(pilot_request_reason);
        return true;
    }
    if (!mode_changed) {
        return true;
    }
    const AuthorityReason authority_reason = pilot_or_gcs_reason(mode_reason);
    if (authority_reason != AuthorityReason::NONE) {
        release_authority(authority_reason);
        return true;
    }
    if (mode_reason == ModeReason::DDS_COMMAND || in_external_control_mode()) {
        // the companion changed the mode itself, or the vehicle changed
        // to a mode that the companion flies
        return true;
    }
    // the autopilot changed the mode by itself (the end of a mission, a
    // script): no latch
    release_authority(AuthorityReason::FAILSAFE_MODE_CHANGE);
    return true;
}

/*
  stop the vehicle acting on what the companion last asked for
 */
void AP_ExternalControl::stop_following_companion(bool commanded, bool hold_position)
{
    // never leave the vehicle following something the companion asked for
    if (hold_position && commanded && hal.util->get_soft_armed() && in_external_control_mode()) {
        if (!hold()) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: hold failed");
        }
    }
}

bool AP_ExternalControl::request_authority(AuthorityReason &deny_reason, uint32_t &session)
{
    session = 0;
    if (sample_cutoff()) {
        deny_reason = AuthorityReason::RC_CUTOFF;
        note_rejected(Result::NO_AUTHORITY);
        return false;
    }

    // Vortex F-19 (S-81): no authority while a trust latch is set
    bool latched;
    {
        WITH_SEMAPHORE(sem);
        latched = auth.latch_reason != LatchReason::NONE;
    }
    if (latched) {
        deny_reason = AuthorityReason::LATCHED;
        note_rejected(Result::NO_AUTHORITY);
        return false;
    }

    if (!has_authority()) {
        grant();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ExtCtrl: companion authority granted");
    } else {
        // each accepted request makes a new session. The state and the
        // change count stay.
        WITH_SEMAPHORE(sem);
        new_session_locked();
    }
    deny_reason = AuthorityReason::NONE;
    WITH_SEMAPHORE(sem);
    session = auth.session;
    return true;
}

void AP_ExternalControl::release_authority(AuthorityReason reason)
{
    release(reason, true);
}

void AP_ExternalControl::release(AuthorityReason reason, bool hold_position)
{
    bool commanded;
    {
        WITH_SEMAPHORE(sem);
        if (auth.state == AuthorityState::RELEASED) {
            return;
        }
        commanded = auth.following;
        set_state(AuthorityState::RELEASED, reason);
        auth.streaming = false;
        auth.following = false;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: companion authority released (%u)", unsigned(reason));

    stop_following_companion(commanded, hold_position);
}

/*
  proof of life from the companion. Vortex F-19 (EC-18): it counts only
  with the session number of the last grant, and with a counter that is
  not the counter of the last heartbeat that counted.
 */
void AP_ExternalControl::heartbeat(uint32_t session, uint32_t counter)
{
    WITH_SEMAPHORE(sem);
    if (session == 0 || session != auth.session) {
        return;
    }
    if (auth.have_counter && counter == auth.last_counter) {
        return;
    }
    auth.last_counter = counter;
    auth.have_counter = true;
    auth.last_heartbeat_ms = now_ms();
    auth.heartbeat_seen = true;
}

bool AP_ExternalControl::has_authority() const
{
    WITH_SEMAPHORE(sem);
    return auth.state != AuthorityState::RELEASED;
}

AP_ExternalControl::Result AP_ExternalControl::check_authority(bool deliberate)
{
    return authority_check(deliberate, true);
}

AP_ExternalControl::Result AP_ExternalControl::check_held_authority()
{
    return authority_check(true, false);
}

AP_ExternalControl::Result AP_ExternalControl::authority_check(bool deliberate, bool implicit_grant)
{
    // a mode change by the pilot or the ground station that the watchdog
    // has not looked at yet has to take effect before this command does
    if (!check_mode_change()) {
        return Result::NO_AUTHORITY;
    }

    if (sample_cutoff()) {
        return Result::NO_AUTHORITY;
    }

    {
        WITH_SEMAPHORE(sem);
        // Vortex F-19 (S-81): a trust latch refuses each command, also
        // with implicit authority
        if (auth.latch_reason != LatchReason::NONE) {
            return Result::NO_AUTHORITY;
        }
        if (auth.state != AuthorityState::RELEASED) {
            return Result::ACCEPTED;
        }
        if (!config.implicit_authority || !implicit_grant) {
            return Result::NO_AUTHORITY;
        }
        // Authority that was taken away is not taken back by a setpoint
        // stream that simply carries on, or the pilot and the ground
        // station could never keep the vehicle.
        const bool taken_away = auth.reason != AuthorityReason::NONE &&
                                auth.reason != AuthorityReason::RELEASED_BY_COMPANION;
        if (taken_away && !deliberate) {
            return Result::NO_AUTHORITY;
        }
    }

    // legacy behaviour: a command takes authority
    grant();
    return Result::ACCEPTED;
}

void AP_ExternalControl::note_setpoint(SetpointType type, bool streaming)
{
    WITH_SEMAPHORE(sem);
    if (auth.state == AuthorityState::RELEASED) {
        return;
    }
    auth.last_setpoint_ms = now_ms();
    auth.have_setpoint = true;
    auth.following = true;
    auth.setpoint_type = type;
    auth.streaming = streaming;
    auth.last_result = Result::ACCEPTED;
    auth.accepted_count++;
    if (auth.state == AuthorityState::HOLD) {
        set_state(AuthorityState::ACTIVE, AuthorityReason::SETPOINT_RESUMED);
    }
}

/*
  record a refused command or setpoint.
  Vortex F-19 (S-81, decision Q-12): the results INVALID, UNSUPPORTED and
  DENIED are bad data. BAD_DATA_COUNT of them in BAD_DATA_WINDOW_MS, while
  the vehicle is armed, set the latch. NO_AUTHORITY does not count: a
  stream that continues after the pilot took the vehicle must not set a
  latch. NOT_READY does not count: it is a state race.
  This function only sets the latch and a flag. update() does the release
  and the loss action in the main thread.
 */
void AP_ExternalControl::note_rejected(Result why)
{
    const bool armed = hal.util->get_soft_armed();

    WITH_SEMAPHORE(sem);
    auth.last_result = why;
    auth.rejected_count++;
    if (!armed) {
        return;
    }
    switch (why) {
    case Result::INVALID:
    case Result::UNSUPPORTED:
    case Result::DENIED:
        break;
    default:
        return;
    }
    const uint32_t time_ms = now_ms();
    auth.bad_ms[auth.bad_index] = time_ms;
    auth.bad_index = (auth.bad_index + 1) % BAD_DATA_COUNT;
    if (auth.bad_count < BAD_DATA_COUNT) {
        auth.bad_count++;
    }
    if (auth.bad_count < BAD_DATA_COUNT) {
        return;
    }
    // the ring is full: bad_index is at the oldest time, BAD_DATA_COUNT - 1
    // results before this one
    if (time_ms - auth.bad_ms[auth.bad_index] > BAD_DATA_WINDOW_MS) {
        return;
    }
    auth.bad_count = 0;
    if (set_latch_locked(LatchReason::BAD_DATA)) {
        auth.bad_data_event = true;
    }
}

void AP_ExternalControl::gcs_override()
{
    if (has_authority()) {
        release_authority(AuthorityReason::GCS_OVERRIDE);
    }
}

// carry out the configured heartbeat loss action
void AP_ExternalControl::do_loss_action(LossAction action)
{
    switch (action) {
    case LossAction::RTL:
        if (return_to_launch(true, ModeReason::FAILSAFE)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: companion lost, returning");
            return;
        }
        FALLTHROUGH;
    case LossAction::LAND:
        if (land(ModeReason::FAILSAFE)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: companion lost, landing");
            return;
        }
        FALLTHROUGH;
    case LossAction::HOLD:
        break;
    }
    if (hold()) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: companion lost, holding");
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: companion lost, hold failed");
    }
}

/*
  Vortex F-19 (S-81, decision Q-4): the companion failed while it had
  authority: its heartbeat or its link stopped, or it sent bad data.
  The latch is set only when the vehicle is armed (decision Q-13). The
  authority goes. If the companion flies the vehicle, the vehicle does
  the loss action. Main thread only.
 */
void AP_ExternalControl::companion_lost(AuthorityReason reason, LatchReason latch, const char *text)
{
    const bool armed = hal.util->get_soft_armed();
    const bool under_control = armed && in_external_control_mode();
    LossAction loss_action;
    {
        WITH_SEMAPHORE(sem);
        if (armed) {
            UNUSED_RESULT(set_latch_locked(latch));
        }
        loss_action = config.loss_action;
        set_state(AuthorityState::RELEASED, reason);
        auth.streaming = false;
        auth.following = false;
    }
    report_latch();

    // the loss action moves the vehicle, so no hold is asked for here
    if (under_control) {
        do_loss_action(loss_action);
        // the action may have changed the flight mode
        sync_mode();
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s", text);
    }
}

/*
  run the watchdog.  Called from the main thread.
 */
void AP_ExternalControl::update()
{
    // anybody else changing the flight mode takes authority away
    if (!check_mode_change()) {
        return;
    }

    // before the arm request: one queued just before a pilot or GCS disarm
    // must not go through
    check_disarm();

    // Vortex F-19 (S-81, S-103): a crash event that is not seen as a
    // disarm method (the vehicle armed again, or the event has no disarm)
    uint32_t crash_count = 0;
    if (crash_event_count(crash_count) && crash_count != auth.last_crash_count) {
        auth.last_crash_count = crash_count;
        set_latch(LatchReason::CRASH);
        release(AuthorityReason::AUTOPILOT_DISARM, false);
    }

    run_arm_request();

    // the events that a different thread recorded
    bool link_lost;
    bool bad_data;
    {
        WITH_SEMAPHORE(sem);
        link_lost = auth.link_lost_event;
        auth.link_lost_event = false;
        bad_data = auth.bad_data_event;
        auth.bad_data_event = false;
    }
    // the text of a latch that a different thread set
    report_latch();

    // the cut-off switch is read also when the companion has no authority,
    // so that companion_locked_out() is correct for the other link
    const bool cutoff = sample_cutoff();

    if (!has_authority()) {
        return;
    }

    if (cutoff) {
        release_authority(AuthorityReason::RC_CUTOFF);
        return;
    }

    if (bad_data) {
        companion_lost(AuthorityReason::BAD_DATA, LatchReason::BAD_DATA, "ExtCtrl: companion sent bad data");
        return;
    }
    if (link_lost) {
        companion_lost(AuthorityReason::HEARTBEAT_TIMEOUT, LatchReason::LINK_LOST, "ExtCtrl: companion link lost");
        return;
    }

    const bool under_control = in_external_control_mode() && hal.util->get_soft_armed();

    bool heartbeat_lost = false;
    bool setpoint_stale = false;
    {
        WITH_SEMAPHORE(sem);
        // the time must be sampled with the semaphore held so that it can
        // never be older than a timestamp written by another thread
        const uint32_t time_ms = now_ms();

        if (!under_control) {
            // A stream only has to be kept up while it flies the vehicle.
            // Forgetting it here stops an old stream from tripping the
            // watchdog the moment the vehicle is armed in guided mode again.
            auth.streaming = false;
        }

        // with implicit authority the heartbeat is only enforced once the
        // companion has shown that it sends one
        const bool heartbeat_required = !config.implicit_authority || auth.heartbeat_seen;
        if (config.heartbeat_timeout_ms != 0 && heartbeat_required &&
            time_ms - auth.last_heartbeat_ms > config.heartbeat_timeout_ms) {
            heartbeat_lost = true;
        } else if (config.setpoint_timeout_ms != 0 &&
                   auth.state == AuthorityState::ACTIVE &&
                   auth.streaming && under_control &&
                   time_ms - auth.last_setpoint_ms > config.setpoint_timeout_ms) {
            setpoint_stale = true;
            set_state(AuthorityState::HOLD, AuthorityReason::SETPOINT_TIMEOUT);
            auth.streaming = false;
            // the vehicle is told to hold below, which ends the companion's last command
            auth.following = false;
        }
    }

    if (heartbeat_lost) {
        // stage 2: the companion is gone
        companion_lost(AuthorityReason::HEARTBEAT_TIMEOUT, LatchReason::HEARTBEAT_TIMEOUT, "ExtCtrl: companion heartbeat lost");
        return;
    }

    if (setpoint_stale) {
        // stage 1: stop following a setpoint nobody is refreshing. This
        // is normal use: it sets no latch (S-81)
        if (hold()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: setpoint timeout, holding");
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: setpoint timeout, hold failed");
        }
    }
}

void AP_ExternalControl::get_status(Status &status) const
{
    const bool cutoff = rc_cutoff_active();

    WITH_SEMAPHORE(sem);
    const uint32_t time_ms = now_ms();
    status.state = auth.state;
    status.reason = auth.reason;
    status.setpoint_type = auth.setpoint_type;
    status.last_result = auth.last_result;
    status.rc_cutoff = cutoff;
    status.heartbeat_seen = auth.heartbeat_seen;
    status.setpoint_age_ms = auth.have_setpoint ? time_ms - auth.last_setpoint_ms : UINT32_MAX;
    status.heartbeat_age_ms = auth.heartbeat_seen ? time_ms - auth.last_heartbeat_ms : UINT32_MAX;
    status.accepted_count = auth.accepted_count;
    status.rejected_count = auth.rejected_count;
    status.change_count = auth.change_count;
    status.latch_reason = auth.latch_reason;
    status.session = auth.session;
}

/*
  Vortex F-19 (S-90, S-105): companion control with no RC cut-off channel
  must not arm. An airframe with no RC receiver by design declares that
  with an option.
 */
bool AP_ExternalControl::prearm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    WITH_SEMAPHORE(sem);
    if (config.companion_enabled && config.rc_cutoff_channel == 0 && !config.no_rc_by_design) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Companion cut-off not set (DDS_RC_CUT_CH)");
        return false;
    }
    return true;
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
  work out why the vehicle refused a setpoint
 */
AP_ExternalControl::Result AP_ExternalControl::refusal_reason() const
{
    if (!in_external_control_mode() || !hal.util->get_soft_armed()) {
        return Result::NOT_READY;
    }
    return Result::DENIED;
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
  the checks of a position target (EC-07, EC-14):
  - the altitude floor of the companion (S-102). It is not a fence and it
    does not act on the pilot. A target below the floor is INVALID. A
    height above the terrain is compared with the floor as it is.
  - each fence that is on, for each vehicle.
 */
AP_ExternalControl::Result AP_ExternalControl::check_position_target(const Location &loc, const Limits &limits) const
{
    float alt_min_m;
    {
        WITH_SEMAPHORE(sem);
        alt_min_m = config.alt_min_m;
    }
    if (limits.altitude_floor && !is_negative(alt_min_m)) {
        float height_m;
        if (loc.get_alt_frame() == Location::AltFrame::ABOVE_TERRAIN) {
            height_m = loc.alt * 0.01f;
        } else if (!height_above_home_m(loc, height_m)) {
            // the height is not known: this is a state, it is not bad data
            return Result::NOT_READY;
        }
        if (height_m < alt_min_m) {
            return Result::INVALID;
        }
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

AP_ExternalControl::Result AP_ExternalControl::companion_malformed(bool deliberate)
{
    Result result = check_authority(deliberate);
    if (result == Result::ACCEPTED) {
        result = Result::INVALID;
    }
    note_rejected(result);
    return result;
}

AP_ExternalControl::Result AP_ExternalControl::companion_trajectory(const TrajectorySetpoint &setpoint)
{
    const Result authority = check_authority(false);
    if (authority != Result::ACCEPTED) {
        note_rejected(authority);
        return authority;
    }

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
        return finish(Result::INVALID, type, streaming);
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
        return finish(Result::INVALID, type, streaming);
    }
    if (sp.use_acceleration) {
        if (is_positive(limits.accel_ne_mss) && sp.acceleration_ned_mss.xy().length() > limits.accel_ne_mss * LIMIT_TOLERANCE) {
            return finish(Result::INVALID, type, streaming);
        }
        if (is_positive(limits.accel_d_mss) && fabsf(sp.acceleration_ned_mss.z) > limits.accel_d_mss * LIMIT_TOLERANCE) {
            return finish(Result::INVALID, type, streaming);
        }
    }

    // a position target: the altitude floor and the fence
    if (sp.use_position) {
        Location loc;
        if (!local_position_to_location(sp.position_ned_m, loc)) {
            return finish(refusal_reason(), type, streaming);
        }
        const Result target = check_position_target(loc, limits);
        if (target != Result::ACCEPTED) {
            return finish(target, type, streaming);
        }
    }

    if (!set_trajectory(sp)) {
        return finish(refusal_reason(), type, streaming);
    }
    return finish(Result::ACCEPTED, type, streaming);
}

AP_ExternalControl::Result AP_ExternalControl::companion_global_position(const Location &loc)
{
    const Result authority = check_authority(false);
    if (authority != Result::ACCEPTED) {
        note_rejected(authority);
        return authority;
    }
    const SetpointType type = SetpointType::GLOBAL_POSITION;
    if (!loc.check_latlng()) {
        return finish(Result::INVALID, type, false);
    }
    const Result target = check_position_target(loc, vehicle_limits());
    if (target != Result::ACCEPTED) {
        return finish(target, type, false);
    }
    if (!set_global_position(loc)) {
        return finish(refusal_reason(), type, false);
    }
    return finish(Result::ACCEPTED, type, false);
}

// the common part of the velocity setpoints. The caller made the authority check
AP_ExternalControl::Result AP_ExternalControl::velocity_setpoint(const Vector3f &velocity_ned_ms, float yaw_rate_rads)
{
    const SetpointType type = SetpointType::VELOCITY;
    // NaN for the yaw rate means "do not control yaw"
    if (!within(velocity_ned_ms.x, velocity_ned_ms.y, velocity_ned_ms.z, SETPOINT_MAX_VELOCITY_MS) ||
        (!isnan(yaw_rate_rads) && !within(yaw_rate_rads, SETPOINT_MAX_RATE_RADS))) {
        return finish(Result::INVALID, type, true);
    }
    if (!velocity_within(velocity_ned_ms, vehicle_limits())) {
        return finish(Result::INVALID, type, true);
    }
    if (!set_linear_velocity_and_yaw_rate(velocity_ned_ms, yaw_rate_rads)) {
        return finish(refusal_reason(), type, true);
    }
    return finish(Result::ACCEPTED, type, true);
}

AP_ExternalControl::Result AP_ExternalControl::companion_velocity(const Vector3f &velocity_ned_ms, float yaw_rate_rads)
{
    const Result authority = check_authority(false);
    if (authority != Result::ACCEPTED) {
        note_rejected(authority);
        return authority;
    }
    return velocity_setpoint(velocity_ned_ms, yaw_rate_rads);
}

AP_ExternalControl::Result AP_ExternalControl::companion_body_velocity(const Vector3f &velocity_frd_ms, float yaw_rate_rads)
{
    const Result authority = check_authority(false);
    if (authority != Result::ACCEPTED) {
        note_rejected(authority);
        return authority;
    }
    float yaw_rad;
    if (!get_yaw_rad(yaw_rad)) {
        return finish(refusal_reason(), SetpointType::VELOCITY, true);
    }
    // a value that is not finite stays not finite, and the common part refuses it
    return velocity_setpoint(heading_frame_to_ned(velocity_frd_ms, yaw_rad), yaw_rate_rads);
}

AP_ExternalControl::Result AP_ExternalControl::companion_airspeed(float airspeed_ms)
{
    const Result authority = check_authority(false);
    if (authority != Result::ACCEPTED) {
        note_rejected(authority);
        return authority;
    }
    const SetpointType type = SetpointType::AIRSPEED;
    if (!within(airspeed_ms, SETPOINT_MAX_VELOCITY_MS)) {
        return finish(Result::INVALID, type, false);
    }
    if (!set_airspeed(airspeed_ms)) {
        return finish(refusal_reason(), type, false);
    }
    return finish(Result::ACCEPTED, type, false);
}

AP_ExternalControl::Result AP_ExternalControl::companion_attitude(const AttitudeSetpoint &setpoint)
{
    const Result authority = check_authority(false);
    if (authority != Result::ACCEPTED) {
        note_rejected(authority);
        return authority;
    }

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
        return finish(Result::INVALID, type, true);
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
            return finish(Result::INVALID, type, true);
        }
    }
    for (uint8_t i = 0; i < 3; i++) {
        if (is_positive(limits.rate_max_rads[i]) && fabsf(sp.body_rates_rads[i]) > limits.rate_max_rads[i] * LIMIT_TOLERANCE) {
            return finish(Result::INVALID, type, true);
        }
    }
    if (sp.use_thrust) {
        if (is_positive(limits.thrust_max) && (sp.thrust < limits.thrust_min || sp.thrust > limits.thrust_max)) {
            return finish(Result::INVALID, type, true);
        }
    } else {
        if (is_positive(limits.speed_up_ms) && sp.climb_rate_ms > limits.speed_up_ms * LIMIT_TOLERANCE) {
            return finish(Result::INVALID, type, true);
        }
        if (is_positive(limits.speed_down_ms) && -sp.climb_rate_ms > limits.speed_down_ms * LIMIT_TOLERANCE) {
            return finish(Result::INVALID, type, true);
        }
    }

    // a vehicle on the ground goes into the air only with the takeoff command
    if (is_positive(limits.lean_max_rad) && landed()) {
        return finish(Result::NOT_READY, type, true);
    }

    if (!set_attitude(sp)) {
        return finish(refusal_reason(), type, true);
    }
    return finish(Result::ACCEPTED, type, true);
}

/*
  Vortex F-19 (EC-01, S-88): the companion can select only the guided
  mode of the vehicle. It enters the land and return modes with a command.
 */
AP_ExternalControl::Result AP_ExternalControl::companion_set_mode(uint8_t mode)
{
    Result result = check_authority();
    if (result == Result::ACCEPTED) {
        uint8_t guided_mode;
        if (!companion_mode(guided_mode)) {
            result = Result::UNSUPPORTED;
        } else if (mode != guided_mode) {
            result = Result::DENIED;
        } else if (!set_vehicle_mode(guided_mode)) {
            result = Result::DENIED;
        }
    }
    companion_changed_mode();
    if (result != Result::ACCEPTED) {
        note_rejected(result);
    }
    return result;
}

/*
  Vortex F-19 (EC-02): the takeoff command. The vehicle must be armed, on
  the ground and in the guided mode itself. The point at the takeoff
  height must be inside the fence.
 */
AP_ExternalControl::Result AP_ExternalControl::takeoff_command(float alt_m)
{
    if (!is_positive(alt_m) || alt_m > SETPOINT_MAX_POSITION_M) {
        return Result::INVALID;
    }
    if (!hal.util->get_soft_armed()) {
        return Result::NOT_READY;
    }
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
    if (!get_current_location(loc)) {
        return Result::DENIED;
    }
    loc.set_alt_m(alt_m, Location::AltFrame::ABOVE_HOME);
    if (!inside_fence(loc)) {
        return Result::DENIED;
    }
    if (!start_takeoff(alt_m)) {
        return Result::DENIED;
    }
    return Result::ACCEPTED;
}

AP_ExternalControl::Result AP_ExternalControl::companion_command(Command command, float param)
{
    Result result = check_authority();
    if (result == Result::ACCEPTED && !isfinite(param)) {
        result = Result::INVALID;
    }
    if (result == Result::ACCEPTED) {
        switch (command) {
        case Command::HOLD:
            if (!in_external_control_mode()) {
                // a mode that the companion entered itself (its own land
                // or return): select the guided mode again, then hold
                uint8_t mode;
                uint8_t guided_mode;
                ModeReason mode_reason;
                if (get_vehicle_mode(mode, mode_reason) && mode_reason == ModeReason::DDS_COMMAND && companion_mode(guided_mode)) {
                    UNUSED_RESULT(set_vehicle_mode(guided_mode));
                }
            }
            if (!in_external_control_mode()) {
                result = Result::NOT_READY;
            } else if (!hold()) {
                result = Result::DENIED;
            }
            break;

        case Command::LAND:
            result = land(ModeReason::DDS_COMMAND) ? Result::ACCEPTED : Result::DENIED;
            break;

        case Command::RTL:
            result = return_to_launch(param >= 0.5f, ModeReason::DDS_COMMAND) ? Result::ACCEPTED : Result::DENIED;
            break;

        case Command::GUIDED: {
            uint8_t guided_mode;
            if (!companion_mode(guided_mode)) {
                result = Result::UNSUPPORTED;
            } else if (!set_vehicle_mode(guided_mode)) {
                result = Result::DENIED;
            }
            break;
        }

        case Command::TAKEOFF:
            result = takeoff_command(param);
            break;

        case Command::END_SEGMENT:
            // Vortex F-19, F-22 (S-106): the vehicle ends the segment at
            // its next mission update. No segment: a state, not bad data
            result = end_segment() ? Result::ACCEPTED : Result::NOT_READY;
            break;

        default:
            result = Result::UNSUPPORTED;
            break;
        }
    }

    // land, return and the guided mode change the flight mode
    companion_changed_mode();

    if (result != Result::ACCEPTED) {
        note_rejected(result);
    } else if (command == Command::HOLD || command == Command::TAKEOFF) {
        // A hold is a state, not a setpoint that has to be refreshed. The
        // climb of a takeoff is the companion's doing, so it is stopped if
        // authority is taken away.
        note_setpoint(SetpointType::NONE, false);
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
