#include "AP_ExternalControl.h"

#if AP_EXTERNAL_CONTROL_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>

extern const AP_HAL::HAL& hal;

// RC cut-off switch is considered high at or above this PWM
static constexpr uint16_t RC_CUTOFF_PWM_HIGH = 1700;

// how long a thread waits for the main thread to carry out its arming request
static constexpr uint32_t ARM_REQUEST_TIMEOUT_MS = 5000;

// singleton instance
AP_ExternalControl *AP_ExternalControl::singleton;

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

bool AP_ExternalControl::queue_arm_request(bool arm_vehicle, AP_Arming::Method method, bool do_checks)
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
    arm_request.method = method;
    arm_request.do_checks = do_checks;
    arm_request.result = false;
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

bool AP_ExternalControl::arm_from_thread(bool arm_vehicle, AP_Arming::Method method, bool do_checks)
{
    if (!queue_arm_request(arm_vehicle, method, do_checks)) {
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
    bool do_checks;
    AP_Arming::Method method;
    {
        WITH_SEMAPHORE(sem);
        if (!arm_request.pending || arm_request.started) {
            return;
        }
        arm_request.started = true;
        arm_vehicle = arm_request.arm;
        do_checks = arm_request.do_checks;
        method = arm_request.method;
    }

    // authority may have been taken away since the request was made
    bool result = false;
    if (has_authority() && !rc_cutoff_active()) {
        result = arm_vehicle ? arm(method, do_checks) : disarm(method, do_checks);
    }

    WITH_SEMAPHORE(sem);
    arm_request.result = result;
    arm_request.done = true;
}

void AP_ExternalControl::set_config(const Config &new_config)
{
    WITH_SEMAPHORE(sem);
    config = new_config;
}

/*
  return true if the RC cut-off switch is locking the companion out.
  The raw receiver input is used so that an RC override can never mask
  the pilot's switch.
 */
bool AP_ExternalControl::rc_cutoff_active() const
{
    uint8_t channel;
    {
        WITH_SEMAPHORE(sem);
        channel = config.rc_cutoff_channel;
    }
    if (channel == 0) {
        return false;
    }
    return rc_input_pwm(channel) >= RC_CUTOFF_PWM_HIGH;
}

// raw receiver input for an RC channel (numbered from 1), 0 if not available
uint16_t AP_ExternalControl::rc_input_pwm(uint8_t channel) const
{
    if (channel == 0 || channel > hal.rcin->num_channels()) {
        return 0;
    }
    return hal.rcin->read(channel - 1);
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

// remove all RC overrides
void AP_ExternalControl::clear_rc_overrides()
{
#if AP_RC_CHANNEL_ENABLED
    RC_Channels::clear_overrides();
#endif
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

/*
  a disarm by the pilot or the ground station takes authority away, so the
  companion can never undo it on its own: an arm request it queued before
  the disarm is refused, and it has to ask for authority again. Its own
  disarm, landing and failsafe disarms leave authority alone.
 */
void AP_ExternalControl::check_disarm()
{
    const bool armed = hal.util->get_soft_armed();
    const bool just_disarmed = was_armed && !armed;
    was_armed = armed;
    if (!just_disarmed || !has_authority()) {
        return;
    }
    AP_Arming::Method method;
    if (!get_last_disarm_method(method)) {
        return;
    }
    switch (method) {
    case AP_Arming::Method::RUDDER:
    case AP_Arming::Method::AUXSWITCH:
        release_authority(AuthorityReason::PILOT_DISARM);
        break;
    case AP_Arming::Method::MAVLINK:
        release_authority(AuthorityReason::GCS_DISARM);
        break;
    default:
        break;
    }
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

// give the companion authority
void AP_ExternalControl::grant()
{
    // authority applies from the flight mode the vehicle is in now.  Mode
    // changes from before this moment must not count against the companion.
    sync_mode();

    WITH_SEMAPHORE(sem);
    set_state(AuthorityState::ACTIVE, AuthorityReason::GRANTED);
    auth.streaming = false;
    auth.have_setpoint = false;
    auth.following = false;
    auth.rc_override_used = false;
    auth.setpoint_type = SetpointType::NONE;
    auth.heartbeat_seen = false;
    // the heartbeat watchdog runs from the moment authority is granted
    auth.last_heartbeat_ms = now_ms();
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
    {
        WITH_SEMAPHORE(sem);
        mode_changed = auth.have_last_mode && (mode != auth.last_mode || mode_reason != auth.last_mode_reason);
        auth.last_mode = mode;
        auth.last_mode_reason = mode_reason;
        auth.have_last_mode = true;
        held = auth.state != AuthorityState::RELEASED;
    }

    if (!held || !mode_changed || in_external_control_mode()) {
        return true;
    }

    switch (mode_reason) {
    case ModeReason::DDS_COMMAND:
        // the companion changed the mode itself
        break;
    case ModeReason::RC_COMMAND:
    case ModeReason::AUX_FUNCTION:
        release_authority(AuthorityReason::PILOT_MODE_CHANGE);
        break;
    case ModeReason::GCS_COMMAND:
        release_authority(AuthorityReason::GCS_MODE_CHANGE);
        break;
    default:
        release_authority(AuthorityReason::FAILSAFE_MODE_CHANGE);
        break;
    }
    return true;
}

/*
  stop the vehicle acting on what the companion last asked for
 */
void AP_ExternalControl::stop_following_companion(bool commanded, bool rc_overrides, bool hold_position)
{
    if (rc_overrides) {
        // give the sticks back to the pilot now, not when the overrides time out
        clear_rc_overrides();
    }

    // never leave the vehicle following something the companion asked for
    if (hold_position && commanded && hal.util->get_soft_armed() && in_external_control_mode()) {
        if (!hold()) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ExtCtrl: hold failed");
        }
    }
}

bool AP_ExternalControl::request_authority(AuthorityReason &deny_reason)
{
    if (rc_cutoff_active()) {
        deny_reason = AuthorityReason::RC_CUTOFF;
        note_rejected(Result::NO_AUTHORITY);
        return false;
    }

    if (!has_authority()) {
        grant();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ExtCtrl: companion authority granted");
    }
    deny_reason = AuthorityReason::NONE;
    return true;
}

void AP_ExternalControl::release_authority(AuthorityReason reason)
{
    bool commanded;
    bool rc_overrides;
    {
        WITH_SEMAPHORE(sem);
        if (auth.state == AuthorityState::RELEASED) {
            return;
        }
        commanded = auth.following;
        rc_overrides = auth.rc_override_used;
        set_state(AuthorityState::RELEASED, reason);
        auth.streaming = false;
        auth.following = false;
        auth.rc_override_used = false;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: companion authority released (%u)", unsigned(reason));

    stop_following_companion(commanded, rc_overrides, true);
}

void AP_ExternalControl::heartbeat()
{
    WITH_SEMAPHORE(sem);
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
    // a mode change by the pilot or the ground station that the watchdog
    // has not looked at yet has to take effect before this command does
    if (!check_mode_change()) {
        return Result::NO_AUTHORITY;
    }

    if (rc_cutoff_active()) {
        return Result::NO_AUTHORITY;
    }

    {
        WITH_SEMAPHORE(sem);
        if (auth.state != AuthorityState::RELEASED) {
            return Result::ACCEPTED;
        }
        if (!config.implicit_authority) {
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

void AP_ExternalControl::note_rejected(Result why)
{
    WITH_SEMAPHORE(sem);
    auth.last_result = why;
    auth.rejected_count++;
}

void AP_ExternalControl::note_rc_override()
{
    WITH_SEMAPHORE(sem);
    if (auth.state != AuthorityState::RELEASED) {
        auth.rc_override_used = true;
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

    run_arm_request();

    if (!has_authority()) {
        return;
    }

    if (rc_cutoff_active()) {
        release_authority(AuthorityReason::RC_CUTOFF);
        return;
    }

    const bool under_control = in_external_control_mode() && hal.util->get_soft_armed();

    bool heartbeat_lost = false;
    bool setpoint_stale = false;
    bool rc_overrides = false;
    LossAction loss_action;
    {
        WITH_SEMAPHORE(sem);
        // the time must be sampled with the semaphore held so that it can
        // never be older than a timestamp written by another thread
        const uint32_t time_ms = now_ms();
        loss_action = config.loss_action;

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
        {
            WITH_SEMAPHORE(sem);
            set_state(AuthorityState::RELEASED, AuthorityReason::HEARTBEAT_TIMEOUT);
            auth.streaming = false;
            auth.following = false;
            rc_overrides = auth.rc_override_used;
            auth.rc_override_used = false;
        }
        // the loss action below moves the vehicle, so no hold is asked for here
        stop_following_companion(false, rc_overrides, false);
        if (under_control) {
            do_loss_action(loss_action);
            // the action may have changed the flight mode
            sync_mode();
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "ExtCtrl: companion heartbeat lost");
        }
        return;
    }

    if (setpoint_stale) {
        // stage 1: stop following a setpoint nobody is refreshing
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
}

namespace AP
{

AP_ExternalControl *externalcontrol()
{
    return AP_ExternalControl::get_singleton();
}

};

#endif // AP_EXTERNAL_CONTROL_ENABLED
