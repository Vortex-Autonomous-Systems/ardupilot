/*
  external control library for MAVLink, DDS and scripting
 */

#pragma once

#include "AP_ExternalControl_config.h"

#if AP_EXTERNAL_CONTROL_ENABLED

#include <AP_Arming/AP_Arming.h>
#include <AP_Common/Location.h>
#include <AP_HAL/Semaphores.h>
#include <AP_Math/AP_Math.h>
#include <AP_Vehicle/ModeReason.h>

class AP_ExternalControl
{
public:

    AP_ExternalControl();

    /*
        Sets the target airspeed.
    */
    virtual bool set_airspeed(const float airspeed) WARN_IF_UNUSED {
        return false;
    }
    /*
      Set linear velocity and yaw rate. Pass NaN for yaw_rate_rads to not control yaw.
      Velocity is in earth frame, NED [m/s].
      Yaw is in earth frame, NED [rad/s].
     */
    virtual bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads) WARN_IF_UNUSED {
        return false;
    }

    /*
        Sets the target global position with standard guided mode behavior.
    */
    virtual bool set_global_position(const Location& loc) WARN_IF_UNUSED {
        return false;
    }

    /*
      Trajectory setpoint in the local earth frame, NED, relative to the EKF origin.
      Any combination of position, velocity and acceleration may be commanded.
      Position alone is a "go to" target; anything involving velocity or
      acceleration is a streaming setpoint which must be refreshed.
     */
    struct TrajectorySetpoint {
        bool use_position;
        bool use_velocity;
        bool use_acceleration;
        Vector3p position_ned_m;
        Vector3f velocity_ned_ms;
        Vector3f acceleration_ned_mss;
        bool use_yaw;
        float yaw_rad;          // earth frame, NED
        bool use_yaw_rate;
        float yaw_rate_rads;    // earth frame, NED
    };
    virtual bool set_trajectory(const TrajectorySetpoint &sp) WARN_IF_UNUSED {
        return false;
    }

    /*
      Attitude or body-rate setpoint.  Attitude is the rotation from the NED
      earth frame to the FRD body frame.  Body rates are in the FRD body frame.
      When use_body_rates is set the attitude is ignored and the vehicle is
      rate controlled.  Vertical control is either normalised collective
      thrust (0 to 1) or a climb rate in m/s (positive up).
     */
    struct AttitudeSetpoint {
        Quaternion attitude;
        Vector3f body_rates_rads;
        bool use_body_rates;
        bool use_thrust;
        float thrust;           // 0 to 1, used when use_thrust is set
        float climb_rate_ms;    // positive up, used when use_thrust is not set
    };
    virtual bool set_attitude(const AttitudeSetpoint &sp) WARN_IF_UNUSED {
        return false;
    }

    /*
        Arm the vehicle
    */
    virtual bool arm(AP_Arming::Method method, bool do_arming_checks) WARN_IF_UNUSED;

    /*
        Disarm the vehicle
    */
    virtual bool disarm(AP_Arming::Method method, bool do_disarm_checks) WARN_IF_UNUSED;

    /*
      Arm or disarm on behalf of a thread other than the main thread.

      Arming can wait for the logger and runs the estimator while it does,
      so it must not be done from another thread, and must not be done with
      the scheduler semaphore held: the main loop would stop for as long as
      it takes.  The request is carried out by the main thread in update()
      while the calling thread waits here for the outcome.  It is refused
      if the companion has lost authority by the time the main thread gets
      to it.  The caller must not hold the scheduler semaphore.
     */
    bool arm_from_thread(bool arm, AP_Arming::Method method, bool do_checks) WARN_IF_UNUSED;

    // the two halves of arm_from_thread(): queue a request for the main
    // thread, and collect its outcome once update() has carried it out.
    bool queue_arm_request(bool arm, AP_Arming::Method method, bool do_checks) WARN_IF_UNUSED;
    bool take_arm_result(bool &result) WARN_IF_UNUSED;
    // give up on a queued request; it is not carried out if it has not been started
    void abandon_arm_request();

    /*
      Stop and hold position without leaving the current external control
      mode.  Used as the first stage of the setpoint watchdog.
     */
    virtual bool hold() WARN_IF_UNUSED {
        return false;
    }

    /*
      Land at the current position.  reason is recorded as the cause of
      the mode change.
     */
    virtual bool land(ModeReason reason) WARN_IF_UNUSED {
        return false;
    }

    /*
      Return to launch.  When smart is true the vehicle retraces its path
      where that is supported, falling back to a normal return.  reason is
      recorded as the cause of the mode change.
     */
    virtual bool return_to_launch(bool smart, ModeReason reason) WARN_IF_UNUSED {
        return false;
    }

    /*
      Return true if the vehicle is in a mode that accepts external control
      setpoints (GUIDED, or guided within AUTO).
     */
    virtual bool in_external_control_mode() const WARN_IF_UNUSED
    {
        return false;
    }

    // ------------------------------------------------------------------
    // Companion authority, watchdog and failsafe
    //
    // A companion computer must hold authority before its commands are
    // accepted.  Authority is taken away whenever the pilot or the ground
    // station takes control, and a two stage watchdog protects against the
    // companion going silent:
    //   stage 1: a streaming setpoint goes stale -> hold position
    //   stage 2: the companion heartbeat is lost -> configured loss action
    // ------------------------------------------------------------------

    enum class AuthorityState : uint8_t {
        RELEASED = 0,   // companion commands are refused
        ACTIVE   = 1,   // companion has authority
        HOLD     = 2,   // companion has authority, a streaming setpoint went stale and the vehicle is holding
    };

    // why the authority state last changed
    enum class AuthorityReason : uint8_t {
        NONE                  = 0,
        GRANTED               = 1,
        RELEASED_BY_COMPANION = 2,
        PILOT_MODE_CHANGE     = 3,
        GCS_MODE_CHANGE       = 4,
        FAILSAFE_MODE_CHANGE  = 5,
        RC_CUTOFF             = 6,
        GCS_OVERRIDE          = 7,
        SETPOINT_TIMEOUT      = 8,
        SETPOINT_RESUMED      = 9,
        HEARTBEAT_TIMEOUT     = 10,
        PILOT_DISARM          = 11,
        GCS_DISARM            = 12,
    };

    // action taken when the companion heartbeat is lost while it is flying the vehicle
    enum class LossAction : uint8_t {
        HOLD = 0,   // hold position and wait for the pilot
        RTL  = 1,   // return to launch, landing if that is not possible
        LAND = 2,   // land at the current position
    };

    enum class SetpointType : uint8_t {
        NONE            = 0,
        VELOCITY        = 1,
        GLOBAL_POSITION = 2,
        LOCAL_POSITION  = 3,
        TRAJECTORY      = 4,
        ACCELERATION    = 5,
        ATTITUDE        = 6,
        BODY_RATE       = 7,
        AIRSPEED        = 8,
    };

    // result of a command or setpoint
    enum class Result : uint8_t {
        ACCEPTED     = 0,
        NO_AUTHORITY = 1,   // companion does not hold authority
        NOT_READY    = 2,   // vehicle is not armed or not in an external control mode
        INVALID      = 3,   // non-finite, out of range or malformed
        UNSUPPORTED  = 4,   // not supported by this vehicle
        DENIED       = 5,   // the vehicle refused the command
    };

    struct Config {
        uint16_t setpoint_timeout_ms;   // stage 1, 0 disables
        uint16_t heartbeat_timeout_ms;  // stage 2, 0 disables
        LossAction loss_action;
        bool implicit_authority;        // grant authority on the first command instead of requiring a request
        uint8_t rc_cutoff_channel;      // RC channel which locks the companion out when high, 0 disables
    };

    struct Status {
        AuthorityState state;
        AuthorityReason reason;
        SetpointType setpoint_type;
        Result last_result;
        bool rc_cutoff;
        bool heartbeat_seen;
        uint32_t setpoint_age_ms;       // UINT32_MAX if no setpoint has been accepted
        uint32_t heartbeat_age_ms;      // UINT32_MAX if no heartbeat has been received
        uint32_t accepted_count;
        uint32_t rejected_count;
        uint16_t change_count;          // increments on every authority state change
    };

    // set the watchdog configuration.  May be called from any thread.
    void set_config(const Config &new_config);

    // request authority for the companion.  On refusal deny_reason gives the cause.
    // The caller must hold the scheduler semaphore if it is not the main thread.
    bool request_authority(AuthorityReason &deny_reason) WARN_IF_UNUSED;

    // give up or take away authority.  If the vehicle was following anything
    // the companion commanded it is told to hold position, and any RC
    // overrides the companion set are removed (only possible with upstream's
    // /ap/joy, which the Vortex build does not compile).
    // The caller must hold the scheduler semaphore if it is not the main thread.
    void release_authority(AuthorityReason reason);

    // proof of life from the companion
    void heartbeat();

    // return true if the companion currently holds authority
    bool has_authority() const;

    // check that a companion command may be acted upon.  Returns ACCEPTED
    // or NO_AUTHORITY.  With implicit authority configured a command takes
    // authority by itself; once authority has been taken away from the
    // companion only a deliberate command (a service request, not a
    // streamed setpoint) takes it back.
    // The caller must hold the scheduler semaphore if it is not the main thread.
    Result check_authority(bool deliberate = true) WARN_IF_UNUSED;

    // record that the vehicle accepted a setpoint.  streaming must be true
    // for setpoints which have to be refreshed (velocity, acceleration,
    // attitude, rates) and false for "go to" targets.
    void note_setpoint(SetpointType type, bool streaming);

    // record a refused command or setpoint
    void note_rejected(Result why);

    // record that the companion has set RC overrides, so that they are
    // removed when it loses authority. Only /ap/joy calls it, and the
    // Vortex build does not compile it (AP_DDS_JOY_SUB_ENABLED 0)
    void note_rc_override();

    // called by the ground station link when the ground station sends a
    // guided mode target.  The ground station outranks the companion.
    void gcs_override();

    // called after the companion has changed the flight mode itself, so
    // that the change is not mistaken for somebody else taking control.
    // The caller must hold the scheduler semaphore if it is not the main thread.
    void companion_changed_mode();

    // run the watchdog.  Must be called from the main thread.
    void update();

    // snapshot of the authority and watchdog state.  May be called from any thread.
    void get_status(Status &status) const;

    static AP_ExternalControl *get_singleton(void) WARN_IF_UNUSED {
        return singleton;
    }
protected:
    ~AP_ExternalControl() {}

    // raw receiver input for an RC channel (numbered from 1), 0 if not available
    virtual uint16_t rc_input_pwm(uint8_t channel) const;

    // current vehicle mode and the reason it was entered, false if there is no vehicle
    virtual bool get_vehicle_mode(uint8_t &mode, ModeReason &reason) const;

    // remove all RC overrides
    virtual void clear_rc_overrides();

    // system time in milliseconds; every authority and watchdog timestamp
    // is taken from here
    virtual uint32_t now_ms() const;

    // how the vehicle was last disarmed, false if that is not known
    virtual bool get_last_disarm_method(AP_Arming::Method &method) const;

private:
    static AP_ExternalControl *singleton;

    // return true if the RC cut-off switch is locking the companion out
    bool rc_cutoff_active() const;

    // change the authority state, must be called with the semaphore held
    void set_state(AuthorityState new_state, AuthorityReason new_reason);

    // carry out the configured heartbeat loss action
    void do_loss_action(LossAction action);

    // remember the current flight mode as the one authority applies to
    void sync_mode();

    // take authority away after a disarm by the pilot or the ground station
    void check_disarm();
    bool was_armed = false;     // main thread only

    // take authority away if somebody other than the companion has changed
    // the flight mode since the last look.  Returns false if there is no vehicle.
    bool check_mode_change() WARN_IF_UNUSED;

    // carry out an arming request queued by another thread
    void run_arm_request();

    // stop the vehicle acting on what the companion last asked for.  hold
    // is false when the caller moves the vehicle itself.
    void stop_following_companion(bool commanded, bool rc_overrides, bool hold_position);

    // give the companion authority
    void grant();

    mutable HAL_Semaphore sem;

    Config config {
        .setpoint_timeout_ms = 500,
        .heartbeat_timeout_ms = 5000,
        .loss_action = LossAction::HOLD,
        .implicit_authority = false,
        .rc_cutoff_channel = 0,
    };

    // an arming or disarming request from another thread, guarded by sem
    struct {
        bool pending;       // queued by the other thread
        bool started;       // taken up by the main thread
        bool done;          // result is valid
        bool arm;
        bool do_checks;
        bool result;
        AP_Arming::Method method;
    } arm_request;

    struct {
        AuthorityState state;
        AuthorityReason reason;
        SetpointType setpoint_type;
        Result last_result;
        bool streaming;             // the last accepted setpoint must be refreshed
        bool have_setpoint;         // a setpoint has been accepted since authority was granted
        bool following;             // the vehicle is acting on something the companion commanded
        bool rc_override_used;      // the companion has set RC overrides since authority was granted
        bool heartbeat_seen;
        uint32_t last_setpoint_ms;
        uint32_t last_heartbeat_ms;
        uint32_t accepted_count;
        uint32_t rejected_count;
        uint16_t change_count;
        // the flight mode, and the reason for it, last seen by the watchdog
        uint8_t last_mode;
        ModeReason last_mode_reason;
        bool have_last_mode;
    } auth;
};


namespace AP
{
AP_ExternalControl *externalcontrol();
};

#endif // AP_EXTERNAL_CONTROL_ENABLED
