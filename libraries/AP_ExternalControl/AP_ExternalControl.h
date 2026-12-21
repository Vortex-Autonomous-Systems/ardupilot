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

      Vortex F-19: the main thread does the request with companion_arm().
      The arm has all the arming checks and the method DDS. It is never a
      forced arm.
     */
    bool arm_from_thread(bool arm) WARN_IF_UNUSED;

    // the two halves of arm_from_thread(): queue a request for the main
    // thread, and collect its outcome once update() has carried it out.
    bool queue_arm_request(bool arm) WARN_IF_UNUSED;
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
      Vortex F-19 (script item fault): in AUTO this is true only in a
      companion segment (in_companion_segment()), never in a
      NAV_SCRIPT_TIME item. The loss action and the hold of the watchdog
      use this function.
     */
    virtual bool in_external_control_mode() const WARN_IF_UNUSED
    {
        return false;
    }

    /*
      Vortex F-19, F-22 (owner ruling S-106): end the active companion
      segment of a mission before a limit ends it. The mission continues
      with its next item. Returns false if no segment is active, and on a
      vehicle with no such segment. It selects no mission item and it
      changes no flight mode. The companion uses companion_command().
      The caller must hold the scheduler semaphore if it is not the main thread.
     */
    virtual bool end_segment() WARN_IF_UNUSED {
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
    //
    // Vortex F-19 (owner rulings S-81, S-103): a trust latch. After a
    // failure of the companion, or after a failsafe took the vehicle, the
    // companion gets no authority until the latch ends. See LatchReason.
    // ------------------------------------------------------------------

    enum class AuthorityState : uint8_t {
        RELEASED = 0,   // companion commands are refused
        ACTIVE   = 1,   // companion has authority
        HOLD     = 2,   // companion has authority, a streaming setpoint went stale and the vehicle is holding
    };

    // why the authority state last changed. The companion reads these
    // numbers: do not change a value.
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
        AUTOPILOT_DISARM      = 13,  // a disarm that is not from the pilot, the station or the companion
        BAD_DATA              = 14,  // too many invalid setpoints or commands (S-113)
        LATCHED               = 15,  // a request was refused because a trust latch is set
        // Vortex F-19 (owner ruling S-112): the pilot or the station selected a
        // mode while the vehicle was armed. A request of the companion is
        // refused and waits for the handover
        PILOT_HAS_CONTROL     = 16,
        HANDOVER_GRANTED      = 17,  // the station or the pilot selected the guided mode for a waiting request
    };

    /*
      Vortex F-19 (S-81, S-103): the trust latch. While the reason is not
      NONE the companion gets no authority, and each of its commands and
      setpoints is refused.
      - CRASH ends when a person arms the next flight, or at a reboot.
      - Each other reason ends at the next disarm.
      The companion reads these numbers: do not change a value.
     */
    enum class LatchReason : uint8_t {
        NONE              = 0,
        HEARTBEAT_TIMEOUT = 1,  // the companion heartbeat stopped while the vehicle was armed
        LINK_LOST         = 2,  // the link to the companion stopped while it had authority and the vehicle was armed
        FAILSAFE          = 3,  // a failsafe action of the vehicle asked for a mode while the vehicle was armed
        CRASH             = 4,  // a crash-check disarm or a parachute release
        BAD_DATA          = 5,  // too many invalid setpoints or commands while the vehicle was armed (S-113)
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

    // Vortex F-19 (S-88): the flight commands of the companion
    enum class Command : uint8_t {
        HOLD    = 1,    // the vehicle's hold in its guided mode
        LAND    = 2,
        RTL     = 3,    // param 1: use the path-retrace return where the vehicle has one
        GUIDED  = 4,    // select the guided mode, the only mode that the companion can select
        TAKEOFF = 5,    // param: height in m
        END_SEGMENT = 6,    // end the active companion segment of a mission (S-106)
    };

    /*
      Vortex F-19: the limits of the vehicle for companion setpoints. A
      value of zero or less means that the vehicle gives no limit of that
      type.
     */
    struct Limits {
        float speed_ne_ms;      // horizontal speed
        float speed_up_ms;      // climb speed
        float speed_down_ms;    // descent speed
        float accel_ne_mss;     // horizontal acceleration
        float accel_d_mss;      // vertical acceleration
        float lean_max_rad;     // tilt of an attitude setpoint
        Vector3f rate_max_rads; // body rates: roll, pitch, yaw
        float thrust_min;       // lowest thrust of an attitude setpoint with thrust
        float thrust_max;       // highest thrust of an attitude setpoint with thrust
        bool altitude_floor;    // the altitude floor of the companion applies to a position target
    };

    struct Config {
        uint16_t setpoint_timeout_ms;   // stage 1, 0 disables
        uint16_t heartbeat_timeout_ms;  // stage 2, 0 disables
        LossAction loss_action;
        bool implicit_authority;        // grant authority on the first command instead of requiring a request
        uint8_t rc_cutoff_channel;      // RC channel which locks the companion out when high, 0 disables
        bool companion_enabled;         // companion control is on (S-90)
        bool companion_running;         // the DDS client runs: a companion can connect (S-101)
        bool no_rc_by_design;          // the airframe has no RC receiver by design (S-90)
        float alt_min_m;                // floor of a companion position target, m above home, negative disables (S-102)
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
        uint16_t change_count;          // increments at each change of the authority state, the latch, pilot_has_control or request_waiting
        LatchReason latch_reason;
        uint32_t session;               // the session number of the last grant or of the waiting request, 0 if there was none
        bool pilot_has_control;         // S-112: the pilot or the station selected a mode while armed
        bool request_waiting;           // S-112: a request of the companion waits for the handover
    };

    // set the watchdog configuration.  May be called from any thread.
    void set_config(const Config &new_config);

    // request authority for the companion.  On refusal deny_reason gives the cause.
    // Vortex F-19: each accepted request makes a new session number. The
    // companion must put that number in each heartbeat. A request is
    // refused while a trust latch is set (deny_reason LATCHED). A request
    // does not move the time of the heartbeat watchdog: only a grant
    // starts it.
    // Vortex F-19 (owner ruling S-112): in the state "pilot has control" a
    // request is refused (deny_reason PILOT_HAS_CONTROL) and kept as a
    // waiting request. session then gives the session number of the
    // waiting request: heartbeats with it keep the request valid.
    // The caller must hold the scheduler semaphore if it is not the main thread.
    bool request_authority(AuthorityReason &deny_reason, uint32_t &session) WARN_IF_UNUSED;

    // give up or take away authority.  If the vehicle was following anything
    // the companion commanded it is told to hold position.
    // Vortex F-19 (S-112): the reason RELEASED_BY_COMPANION also cancels a
    // waiting request. It is always accepted.
    // The caller must hold the scheduler semaphore if it is not the main thread.
    void release_authority(AuthorityReason reason);

    // proof of life from the companion. Vortex F-19: it counts only with
    // the session number of the last grant and with a counter that is not
    // the counter of the last accepted heartbeat. May be called from any thread.
    void heartbeat(uint32_t session, uint32_t counter);

    // return true if the companion currently holds authority
    bool has_authority() const;

    // check that a companion command may be acted upon.  Returns ACCEPTED
    // or NO_AUTHORITY.  With implicit authority configured a command takes
    // authority by itself; once authority has been taken away from the
    // companion only a deliberate command (a service request, not a
    // streamed setpoint) takes it back.
    // Vortex F-19: NO_AUTHORITY while the RC cut-off is on or a latch is set.
    // The caller must hold the scheduler semaphore if it is not the main thread.
    Result check_authority(bool deliberate = true) WARN_IF_UNUSED;

    // the same check, but a command never takes authority by itself
    Result check_held_authority() WARN_IF_UNUSED;

    // record that the vehicle accepted a setpoint.  streaming must be true
    // for setpoints which have to be refreshed (velocity, acceleration,
    // attitude, rates) and false for "go to" targets.
    void note_setpoint(SetpointType type, bool streaming);

    // record a refused command or setpoint. Vortex F-19 (owner ruling S-113):
    // only the result INVALID is bad data. Ten of them in five seconds
    // while the vehicle is armed set the latch BAD_DATA.
    // May be called from any thread.
    void note_rejected(Result why);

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

    // Vortex F-18, F-19 (owner rulings S-80, S-81, S-101): true while the
    // companion must not act on the vehicle through any link, DDS or
    // MAVLink. That is: the RC cut-off is on, or a trust latch is set.
    // The MAVLink boundary reads this for the companion's commands that
    // need no control authority (the gripper).
    // Vortex F-19 (lock-out fault, S-101): it is always false while
    // companion control over DDS is off (Config::companion_running false:
    // DDS is not enabled or the DDS client did not start). Then no latch
    // is set.
    // May be called from any thread.
    bool companion_locked_out() const WARN_IF_UNUSED;

    // Vortex F-19: true if the companion can fly the vehicle now. That is:
    // it has authority, the RC cut-off is off and no latch is set.
    // May be called from any thread.
    bool companion_flight_allowed() const WARN_IF_UNUSED;

    // ------------------------------------------------------------------
    // Vortex F-19 (S-80): the front door for the companion.
    //
    // Each function does these steps in this order: the value checks and
    // the limits of the vehicle (Vortex F-19, implicit authority fault: a
    // refusal here never takes authority), the authority check (a mode
    // change by the pilot or the station, the RC cut-off, the latch, the
    // state), the checks from the state of the vehicle, the call of the
    // vehicle, and the record of the result. DDS calls these
    // functions. A later MAVLink protocol must call the same functions
    // (S-104), so that the two links have one set of rules.
    //
    // The caller must hold the scheduler semaphore if it is not the main thread.
    // ------------------------------------------------------------------

    // a flight command. param: see Command
    Result companion_command(Command command, float param = 0.0f) WARN_IF_UNUSED;

    // Vortex F-19 (script item fault): the authority step of a companion
    // command that has no front door function of its own: the vehicle
    // commands of DDS that do not fly the vehicle (home, fence, servo)
    // and the arm and disarm service. A command can take the implicit
    // authority, as check_authority(). NOT_READY in a NAV_SCRIPT_TIME
    // item while the vehicle is armed. It records a refusal. The caller
    // does the value checks first
    Result companion_command_authority() WARN_IF_UNUSED;

    // select a flight mode. Only the guided mode of the vehicle is
    // accepted (S-88): each other mode number gives DENIED
    Result companion_set_mode(uint8_t mode) WARN_IF_UNUSED;

    // a trajectory setpoint in the earth frame. The yaw angle is not wrapped yet
    Result companion_trajectory(const TrajectorySetpoint &sp) WARN_IF_UNUSED;

    // an attitude or body-rate setpoint. The quaternion is not normalised yet
    Result companion_attitude(const AttitudeSetpoint &sp) WARN_IF_UNUSED;

    // a position target as a location
    Result companion_global_position(const Location &loc) WARN_IF_UNUSED;

    // a velocity in the earth frame, NED. yaw rate NaN: no yaw control
    Result companion_velocity(const Vector3f &velocity_ned_ms, float yaw_rate_rads) WARN_IF_UNUSED;

    // a velocity in the heading frame: x forward, y right, z down, turned
    // by the yaw angle of the vehicle only. The roll and pitch angles of
    // the vehicle do not change the velocity. yaw rate NaN: no yaw control
    Result companion_body_velocity(const Vector3f &velocity_frd_ms, float yaw_rate_rads) WARN_IF_UNUSED;

    // an airspeed target
    Result companion_airspeed(float airspeed_ms) WARN_IF_UNUSED;

    // Vortex F-19 (implicit authority fault): record a setpoint or a
    // request that the request check refused: a frame or a value that
    // cannot be converted, a value out of range or above a limit of the
    // vehicle, a target below the altitude floor (why INVALID),
    // or a command that is not known (why UNSUPPORTED). The request check
    // comes before the authority step: this call never takes authority and
    // never makes a waiting request. Returns NO_AUTHORITY while the RC
    // cut-off is on or a latch is set, else why. INVALID is bad data only
    // while the companion holds authority
    Result companion_malformed(Result why = Result::INVALID);

    // arm or disarm for the companion. The arm has all the arming checks
    // and the method DDS: it is never a forced arm. The disarm is
    // accepted only when the vehicle is landed. The companion must have
    // authority already: this call never takes it. NOT_READY in a
    // NAV_SCRIPT_TIME item while the vehicle is armed. Main thread only: a
    // different thread uses arm_from_thread().
    Result companion_arm(bool arm) WARN_IF_UNUSED;

    // Any thread. These functions only set a flag. update() and
    // check_authority() act on it.
    // note_mode_request(): the vehicle calls it at the start of each
    // request for a flight mode, also when the request fails later and
    // when the mode is the mode of the vehicle already. mode is the number
    // of the requested mode.
    void note_mode_request(uint8_t mode, ModeReason reason);
    // note_link_lost(): the link to the companion stopped
    void note_link_lost();

    // Vortex F-19 (S-90, S-105): companion control with no RC cut-off
    // channel must not arm, unless the airframe has no RC by design. A
    // cut-off channel that gives no input (no channel, or below 800) also
    // stops the arm.
    // Returns false and writes the message if the vehicle must not arm.
    // May be called from any thread.
    bool prearm_check(char *failure_msg, uint8_t failure_msg_len) const WARN_IF_UNUSED;

    // turn a velocity in the heading frame (x forward, y right, z down)
    // into the earth frame NED with the yaw angle only
    static Vector3f heading_frame_to_ned(const Vector3f &velocity_frd_ms, float yaw_rad);

    static AP_ExternalControl *get_singleton(void) WARN_IF_UNUSED {
        return singleton;
    }
protected:
    ~AP_ExternalControl() {}

    // raw receiver input for an RC channel (numbered from 1), 0 if not available
    virtual uint16_t rc_input_pwm(uint8_t channel) const;

    // true if the receiver gives input now and the vehicle has no RC failsafe
    virtual bool rc_input_valid() const;

    // current vehicle mode and the reason it was entered, false if there is no vehicle
    virtual bool get_vehicle_mode(uint8_t &mode, ModeReason &reason) const;

    // system time in milliseconds; every authority and watchdog timestamp
    // is taken from here
    virtual uint32_t now_ms() const;

    // how the vehicle was last disarmed, false if that is not known
    virtual bool get_last_disarm_method(AP_Arming::Method &method) const;

    // the limits of the vehicle. The caller gives a struct with no limits.
    // Returns false if the vehicle changed nothing
    virtual bool get_limits(Limits &limits) const WARN_IF_UNUSED;

    // the number of the guided mode, the only mode that the companion can
    // select. Returns false if the vehicle has none
    virtual bool companion_mode(uint8_t &mode) const WARN_IF_UNUSED;

    // true if the vehicle is on the ground
    virtual bool landed() const WARN_IF_UNUSED;

    // the count of crash events (crash check, parachute release) since boot
    virtual bool crash_event_count(uint32_t &count) const WARN_IF_UNUSED;

    // select a flight mode for the companion
    virtual bool set_vehicle_mode(uint8_t mode) WARN_IF_UNUSED;

    // start a takeoff to a height in m
    virtual bool start_takeoff(float alt_m) WARN_IF_UNUSED;

    // the yaw angle of the vehicle
    virtual bool get_yaw_rad(float &yaw_rad) const WARN_IF_UNUSED;

    // the location of the vehicle
    virtual bool get_current_location(Location &loc) const WARN_IF_UNUSED;

    // the location of a position in m from the EKF origin, NED
    virtual bool local_position_to_location(const Vector3p &position_ned_m, Location &loc) const WARN_IF_UNUSED;

    // the height of a location above home in m
    virtual bool height_above_home_m(const Location &loc, float &height_m) const WARN_IF_UNUSED;

    // true if a location is inside each fence that is on
    virtual bool inside_fence(const Location &loc) const WARN_IF_UNUSED;

    // Vortex F-19 (S-112): tell the stations that the companion asks for
    // control. The caller sends it at most one time in 10 s
    virtual void send_control_request_text();

    // Vortex F-19 (owner ruling S-112 with S-106): true while a companion
    // segment of a mission runs: a NAV_GUIDED_ENABLE item in AUTO
    virtual bool in_companion_segment() const WARN_IF_UNUSED
    {
        return false;
    }

    // Vortex F-19 (segment fault, S-112 with S-106): the identity of the
    // companion segment that runs now. It changes at each start of a
    // segment item, also when the next item is again a segment. The
    // authority for a segment belongs to the identity at the grant
    virtual uint32_t companion_segment_id() const WARN_IF_UNUSED
    {
        return 0;
    }

    // Vortex F-19 (script item fault): true in a NAV_SCRIPT_TIME item of a
    // mission in AUTO. A Lua script flies the vehicle there, not the
    // companion. in_external_control_mode() is false in such an item
    virtual bool in_script_control() const WARN_IF_UNUSED
    {
        return false;
    }

private:
    static AP_ExternalControl *singleton;

    // read the RC cut-off switch into auth.cutoff. Returns the new state
    bool sample_cutoff();

    // return true if the RC cut-off switch is locking the companion out
    bool rc_cutoff_active() const;

    // change the authority state, must be called with the semaphore held
    void set_state(AuthorityState new_state, AuthorityReason new_reason);

    // carry out the configured heartbeat loss action
    void do_loss_action(LossAction action);

    // true if no valid heartbeat came in the heartbeat time limit. Must be
    // called with the semaphore held
    bool heartbeat_expired_locked(uint32_t time_ms) const WARN_IF_UNUSED;

    // remember the current flight mode as the one authority applies to
    void sync_mode();

    // act on a disarm and on an arm: the authority and the latch
    void check_disarm();
    bool was_armed = false;     // main thread only

    // take authority away if somebody other than the companion has changed
    // the flight mode since the last look.  Returns false if there is no vehicle.
    bool check_mode_change() WARN_IF_UNUSED;

    // carry out an arming request queued by another thread
    void run_arm_request();

    // Vortex F-19 (S-112): the state "pilot has control" and the waiting request
    // make the waiting request, or give the one that exists. Returns its session number
    uint32_t make_waiting_request();
    // the waiting request ends. reason NONE keeps the reason of the status.
    // Must be called with the semaphore held
    void end_waiting_locked(AuthorityReason reason);
    // the state "pilot has control" and the waiting request end (the disarm)
    void end_pilot_state(AuthorityReason reason);
    // end the waiting request at its time limit, at the heartbeat loss, at
    // a latch or at the RC cut-off
    void check_waiting(bool cutoff);
    // a selection of the guided mode by the station or the pilot grants the waiting request
    void handover();
    // the text to the stations, at most one time in 10 s
    void report_control_request();

    // stop the vehicle acting on what the companion last asked for.  hold
    // is false when the caller moves the vehicle itself.
    void stop_following_companion(bool commanded, bool hold_position);

    // give the companion authority. It starts the heartbeat watchdog.
    // reason HANDOVER_GRANTED keeps the session number of the waiting request.
    // segment true: the authority is only for a companion segment of the
    // mission of the pilot (S-112 with S-106), the segment that runs now.
    // The state "pilot has control" stays, and a waiting request keeps its
    // session number
    void grant(AuthorityReason reason = AuthorityReason::GRANTED, bool segment = false);

    // true if the authority is only for a companion segment of the mission of the pilot
    bool segment_authority() const WARN_IF_UNUSED;

    // end the authority for a segment when its segment ended or a
    // different segment runs. Returns true if this call ended it
    bool check_segment_end();

    // take the authority away. hold_position false: a failsafe or the
    // loss action has the vehicle
    void release(AuthorityReason reason, bool hold_position);

    // set the trust latch. Returns true if this call set it. CRASH
    // replaces each other reason. No latch while the DDS client does not
    // run. Must be called with the semaphore held
    bool set_latch_locked(LatchReason reason);

    // set the trust latch and send the text
    void set_latch(LatchReason reason);

    // send the text for a latch that a different thread set
    void report_latch();

    // remove the trust latch and send the text
    void clear_latch();

    // make a new session number, must be called with the semaphore held
    // and after ensure_nonce()
    void new_session_locked();

    // make the random part of the session numbers, one time after the boot
    void ensure_nonce();

    // the takeoff command of the companion
    Result takeoff_command(float alt_m);

    // the authority check. implicit_grant false: a command never takes
    // authority by itself
    Result authority_check(bool deliberate, bool implicit_grant);

    // record a refused command or setpoint. bad_data_counts false: an
    // INVALID result does not count for the bad-data latch
    void record_rejected(Result why, bool bad_data_counts);

    // the companion failed while it had authority: the latch (only when
    // armed), the release and the loss action
    void companion_lost(AuthorityReason reason, LatchReason latch, const char *text);

    // why the vehicle refused a setpoint: NOT_READY or DENIED
    Result refusal_reason() const;

    // record a result and return it
    Result finish(Result result, SetpointType type, bool streaming);

    // the authority check of a setpoint. NOT_READY in a script item while
    // the vehicle is armed. It records a refusal
    Result setpoint_authority() WARN_IF_UNUSED;

    // Vortex F-19 (script item fault, S-116): true in a NAV_SCRIPT_TIME
    // item of a mission while the vehicle is armed. The script has the
    // control there: each companion command but the release of the
    // authority gets NOT_READY
    bool script_has_control() const WARN_IF_UNUSED;

    // the altitude floor of a position target: INVALID below it, NOT_READY
    // if the height is not known
    Result check_altitude_floor(const Location &loc, const Limits &limits) const WARN_IF_UNUSED;

    // the checks of a position target: the altitude floor and the fence
    Result check_position_target(const Location &loc, const Limits &limits) const;

    // the checks of a velocity against the limits of the vehicle
    static bool velocity_within(const Vector3f &velocity_ned_ms, const Limits &limits);

    // the value checks and the limits of a velocity in the earth frame
    static bool velocity_valid(const Vector3f &velocity_ned_ms, float yaw_rate_rads, const Limits &limits) WARN_IF_UNUSED;

    // the common part of the velocity setpoints
    Result velocity_setpoint(const Vector3f &velocity_ned_ms, float yaw_rate_rads);

    // the limits of the vehicle, or no limits
    Limits vehicle_limits() const;

    mutable HAL_Semaphore sem;

    Config config {
        .setpoint_timeout_ms = 500,
        .heartbeat_timeout_ms = 5000,
        .loss_action = LossAction::HOLD,
        .implicit_authority = false,
        .rc_cutoff_channel = 0,
        .companion_enabled = false,
        .companion_running = false,
        .no_rc_by_design = false,
        .alt_min_m = 2.0f,
    };

    // an arming or disarming request from another thread, guarded by sem
    struct {
        bool pending;       // queued by the other thread
        bool started;       // taken up by the main thread
        bool done;          // result is valid
        bool arm;
        bool result;
        uint8_t id;         // the number of the request: a result goes only to the request that it is for
    } arm_request {};

    // the number of bad-data results in the time window that sets the latch.
    // It is an enum so that it has no storage (it is the size of an array)
    enum : uint8_t {
        BAD_DATA_COUNT = 10,
    };

    struct {
        AuthorityState state;
        AuthorityReason reason;
        SetpointType setpoint_type;
        Result last_result;
        bool streaming;             // the last accepted setpoint must be refreshed
        bool have_setpoint;         // a setpoint has been accepted since authority was granted
        bool following;             // the vehicle is acting on something the companion commanded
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

        // the trust latch
        LatchReason latch_reason;
        bool latch_report;          // the text for the latch is not sent yet
        // the times of the last bad-data results, a ring
        uint32_t bad_ms[BAD_DATA_COUNT];
        uint8_t bad_index;
        uint8_t bad_count;
        // events that a different thread recorded. update() acts on them
        bool bad_data_event;
        bool failsafe_event;
        bool pilot_request;
        AuthorityReason pilot_request_reason;
        bool link_lost_event;
        // Vortex F-19 (S-112): the state "pilot has control", the waiting
        // request, and the last mode request of the pilot or the station
        bool pilot_control;
        bool waiting;
        uint32_t waiting_ms;        // the time of the waiting request
        bool choice_event;          // a mode request of the pilot or the station that check_mode_change() did not see yet
        uint8_t choice_mode;
        ModeReason choice_reason;
        bool request_text_sent;
        uint32_t request_text_ms;
        // S-112 with S-106: the authority is only for a companion segment
        // of the mission of the pilot. It ends with the segment
        bool segment_only;
        uint32_t segment_id;        // companion_segment_id() at the grant for a segment
        // the session
        uint32_t session;
        uint16_t grant_count;
        uint16_t boot_nonce;
        bool have_nonce;
        uint32_t last_counter;
        bool have_counter;
        // the RC cut-off, with hysteresis
        bool cutoff;
        uint32_t last_crash_count;  // main thread only
    } auth {};
};


namespace AP
{
AP_ExternalControl *externalcontrol();
};

#endif // AP_EXTERNAL_CONTROL_ENABLED
