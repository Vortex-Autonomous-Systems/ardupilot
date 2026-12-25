/*
  external control library for MAVLink, DDS and scripting
 */

#pragma once

#include "AP_ExternalControl_config.h"

#if AP_EXTERNAL_CONTROL_ENABLED

#include "AP_ExternalControl_FenceRule.h"
#include "AP_ExternalControl_LossWait.h"
#include "AP_ExternalControl_Silence.h"
#include "AP_ExternalControl_TimeLimit.h"
#include "AP_ExternalControl_UpdateLock.h"

#include <AP_Arming/AP_Arming.h>
#include <AP_Common/Location.h>
#include <AP_HAL/Semaphores.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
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

      The request is carried out by the main thread in update() while the
      calling thread waits here for the outcome. The caller must not hold
      the scheduler semaphore.

      Vortex F-19 (owner ruling S-125): the main thread does the request
      with companion_arm(). The companion never arms: an arm request gives
      false. A disarm has the disarm checks and is never forced.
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
      mode.  Used by the setpoint watchdog and the hold command.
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
      NAV_SCRIPT_TIME item.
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
    // Vortex F-19 (owner rulings S-122 to S-126): companion control.
    //
    // The flight mode is the authority. The companion flies the vehicle
    // (it is "in control") while the vehicle is armed, in GUIDED or in a
    // companion segment of a mission (NAV_GUIDED_ENABLE, S-116), the
    // pilot's RC cut-off is off, and a fence limits the distance
    // (AP_ExternalControl_FenceRule). The station or the pilot gives control
    // with a choice of GUIDED, and takes it back with a choice of a
    // different mode or with a guided target. There is no request, grant or
    // session.
    //
    // Vortex (owner ruling of 2026-12-25): the operator wins. A guided target
    // of the station or of a script ends the control of the companion. A
    // person gives it back with a new selection of GUIDED. A mode change, the
    // end of the segment and a disarm also end this state.
    //
    // A watchdog acts while the companion is in control:
    //   - a streaming setpoint goes stale -> hold position
    //   - the companion heartbeat stops or the DDS link stops -> the
    //     "companion lost" action (DDS_LOSS_ACT)
    // ------------------------------------------------------------------

    // why the companion last lost control, or the last setpoint timeout.
    // The companion reads these numbers: do not change a value
    enum class ControlReason : uint8_t {
        NONE                  = 0,
        PILOT_MODE_CHANGE     = 1,  // the pilot or the station selected a different mode
        CUT_OFF               = 2,  // the pilot's RC cut-off switch is on
        LINK_LOST             = 3,  // the DDS link to the companion stopped
        HEARTBEAT_LOST        = 4,  // the companion heartbeat stopped
        SETPOINT_TIMEOUT      = 5,  // a streaming setpoint went stale: the vehicle holds
        DISARMED              = 6,  // the vehicle disarmed
        FAILSAFE              = 7,  // a failsafe of the vehicle selected a mode
        COMPANION_MODE_CHANGE = 8,  // the companion selected a different mode (land, return)
        SEGMENT_END           = 9,  // the companion segment of the mission ended
        OTHER_MODE_CHANGE     = 10, // the autopilot or a script selected a different mode
        FENCE_OFF             = 11, // no fence that limits the distance is on
        OTHER_TARGET          = 12, // the station or a script gave a guided target, or the operator paused the flight
    };

    // action taken when the companion is lost while it flies the vehicle
    enum class LossAction : uint8_t {
        HOLD = 0,   // hold position and wait for the pilot, with a return after Config::loss_wait_s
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

    // Vortex: who gave the target that the vehicle has now
    enum class TargetOwner : uint8_t {
        NONE      = 0,  // no target of a source: the vehicle holds by itself, or it has a different mode
        COMPANION = 1,
        OTHER     = 2,  // the station or a script. The vehicle keeps this target when a person gives the control back
    };

    // result of a command or setpoint
    enum class Result : uint8_t {
        ACCEPTED     = 0,
        CUT_OFF      = 1,   // the pilot's RC cut-off switch is on
        NOT_READY    = 2,   // not in control: not armed, not in GUIDED or its segment, a target of the operator, a script item, no fence, or the companion was lost
        INVALID      = 3,   // non-finite, out of range or malformed
        UNSUPPORTED  = 4,   // not supported by this vehicle
        DENIED       = 5,   // the vehicle refused the command
    };

    // Vortex F-19 (S-88): the flight commands of the companion
    enum class Command : uint8_t {
        HOLD    = 1,    // the vehicle's hold in its guided mode
        LAND    = 2,
        RTL     = 3,    // param 1: use the path-retrace return where the vehicle has one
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
        int16_t setpoint_timeout_ms;    // the setpoint watchdog, the value of the parameter (AP_ExternalControl_TimeLimit)
        int16_t heartbeat_timeout_ms;   // the heartbeat watchdog, the value of the parameter
        LossAction loss_action;
        int16_t loss_wait_s;            // Vortex: the wait before the return with LossAction::HOLD, 0 for no return
        uint8_t rc_cutoff_channel;      // RC channel which locks the companion out when high, 0 disables
        bool companion_enabled;         // companion control is on (S-90). If not, there is no loss action in a segment
        bool companion_running;         // the DDS client runs: a companion can connect (S-101)
        bool no_rc_by_design;           // the airframe has no RC receiver by design (S-90)
        float alt_min_m;                // floor of a companion position target, m above home, negative disables (S-102)
    };

    struct Status {
        bool in_control;                // the companion flies the vehicle now
        bool rc_cutoff;
        uint8_t mode;                   // the flight mode number of the vehicle
        bool segment;                   // a companion segment of a mission runs
        ControlReason reason;
        SetpointType setpoint_type;
        Result last_result;
        bool heartbeat_seen;
        uint32_t setpoint_age_ms;       // UINT32_MAX if no setpoint has been accepted
        uint32_t heartbeat_age_ms;      // UINT32_MAX if no heartbeat has been received
        uint32_t accepted_count;
        uint32_t rejected_count;
        uint16_t change_count;          // increments at each change of in_control, rc_cutoff, mode, segment or reason
        TargetOwner target_owner;
        uint32_t segment_limit_ms;      // the time limit of the segment that runs, 0 if it has none. Valid only while segment is true
    };

    // set the watchdog configuration.  May be called from any thread.
    void set_config(const Config &new_config);

    // proof of life from the companion. It counts only with a counter that
    // is not the counter of the last heartbeat that counted. It also ends
    // the state "companion lost". May be called from any thread.
    void heartbeat(uint32_t counter);

    // Vortex F-19 (owner ruling S-126): the companion asks for control.
    // This changes no state. It sends "Companion requests control" to
    // each station, at most one time in 10 s. Returns true if it sent the
    // text, false inside the 10 s. May be called from any thread.
    bool request_control() WARN_IF_UNUSED;

    // true if the companion flies the vehicle now: armed, in GUIDED or in
    // its segment, no safety reason selected that mode, the RC cut-off is
    // off, a fence limits the distance, the operator gave no target, and
    // the companion was not lost.
    // The value of the last watchdog run. May be called from any thread.
    bool in_control() const WARN_IF_UNUSED;

    // record that the vehicle accepted a setpoint.  streaming must be true
    // for setpoints which have to be refreshed (velocity, acceleration,
    // attitude, rates) and false for "go to" targets.
    void note_setpoint(SetpointType type, bool streaming);

    // Vortex F-19: the vehicle calls this for each new guided target that a
    // source outside of the vehicle gives: the station, a script or the
    // companion. The vehicle then does not follow the last setpoint of the
    // companion any more, and the end of that stream must not stop the new
    // target. For a target of the companion, note_setpoint() comes after it.
    // Vortex (owner ruling of 2026-12-25): a target of the station or of a
    // script ends the control of the companion (OTHER_TARGET). A pause is
    // such a target. A call of this class (OwnCall) is not. A target outside
    // of GUIDED and of a segment, or of a disarmed vehicle, has no effect on
    // the control. Returns true if the target comes from this class. Main
    // thread, or with the scheduler semaphore held
    bool note_guided_target();

    // Vortex: the vehicle itself sets a guided target: the entry into
    // GUIDED, the start of a segment, the return of the fence. The stream of
    // the companion ends as in note_guided_target(), but it is no act of a
    // person and the control does not end. May be called from any thread.
    void note_vehicle_target();

    // Vortex: a person acts on the vehicle in its present mode with no new
    // target: the end of a pause, a new speed, or a jump in the mission. The
    // vehicle does not return by itself then (AP_ExternalControl_LossWait). May
    // be called from any thread.
    void note_person();

    // Vortex: the vehicle calls this for each entry into a flight mode, in
    // its set_mode() after the change. The control is a new control then.
    // May be called from any thread.
    void note_mode_entry();

    // Vortex: a source selected the present mode again. If it is the pilot or
    // the station, it is an act of a person. In GUIDED it gives the control
    // back that a target of the operator took: at the next run, so that a
    // target in the same command (MAV_CMD_DO_REPOSITION) keeps the control
    void note_same_mode(ModeReason reason);

    // Vortex: the wait before the return (DDS_LOSS_WAIT) and a lost position.
    // The vehicle calls these functions from the main thread:
    // - true if the wait is active in the present mode, and no person acted
    bool loss_wait_active() const WARN_IF_UNUSED;
    // - true if the parameters permit a wait
    bool loss_wait_on() const WARN_IF_UNUSED;
    // - the vehicle holds now in a mode with ModeReason::FAILSAFE: start the
    //   wait with its full time. Returns this time in s for the text, or 0
    //   with a low battery: the return then comes at once
    uint16_t start_loss_wait_again() WARN_IF_UNUSED;
    // - true if the present mode is the action at the end of this wait, and
    //   no other source selected it again
    bool loss_wait_returns() const WARN_IF_UNUSED;
    // - a lost position stopped this return: start it again, with no new wait
    void start_loss_return_again();

    // record a refused command or setpoint. May be called from any thread.
    void note_rejected(Result why);

    // run the watchdog.  Must be called from the main thread.
    void update();

    // snapshot of the control and watchdog state.  May be called from any thread.
    void get_status(Status &status) const;

    // Vortex F-18, F-19 (owner rulings S-80, S-101): true while the RC
    // cut-off is on. The companion then selects no mode, changes no
    // mission, does not disarm and moves no landing target, through any
    // link, DDS or MAVLink. The DDS client can be off.
    // May be called from any thread.
    bool companion_cut_off() const WARN_IF_UNUSED
    {
        return rc_cutoff_active();
    }

    // Vortex F-19 (S-101): the rule for the gripper only: the RC cut-off is
    // on, and the DDS client runs. While the client does not run
    // (Config::companion_running false), the gripper stays open to the
    // MAVLink link of the companion.
    // May be called from any thread.
    bool companion_locked_out() const WARN_IF_UNUSED;

    // Vortex F-18, F-19 (owner ruling 2026-12-23): the mode rule of the
    // companion, for MAVLink and DDS.
    // - The RC cut-off refuses each mode. The present mode is refused: a
    //   repeat would change the owner of the mode.
    // - On the ground (disarmed): a safety mode or GUIDED.
    // - In flight (armed): a safety mode, and only while the companion has
    //   control, or while the vehicle is in a safety mode that the
    //   companion itself selected in this flight. The companion never
    //   replaces a mode of the pilot, the station or a failsafe.
    struct ModeRule {
        bool armed;
        bool cut_off;           // the RC cut-off is on
        bool in_control;        // the companion has control now
        bool own_safety_mode;   // the present mode is a safety mode of the companion
        bool same_mode;         // the request is for the present mode
        bool safety_mode;       // the request is for a safety mode
        bool guided;            // the request is for GUIDED
    };
    static bool companion_mode_rule(const ModeRule &rule) WARN_IF_UNUSED;
    // the rule now, for a command that selects a safety mode (safety_mode
    // true) or a different mode, with no mode number. A mode that is not a
    // safety mode is always refused. Main thread, or with the scheduler
    // semaphore held
    bool companion_mode_class_allowed(bool safety_mode) const WARN_IF_UNUSED;
    // the rule now, for a mode number of the vehicle. Main thread, or with
    // the scheduler semaphore held
    bool companion_mode_allowed(uint8_t mode) const WARN_IF_UNUSED;

    // Vortex F-18 (owner rulings R2 and R3 of 2026-12-23): the companion
    // changes missions, also in flight. It does not change a mission that a
    // failsafe flies: that would change the path of the failsafe action.
    // The RC cut-off refuses each change. An armed vehicle that waits on the
    // ground in its mission stays there: only a person starts it again.
    // After a target of the operator in a companion segment the companion
    // stays out until the segment ends: a new item is also a new segment.
    struct MissionRule {
        bool cut_off;           // the RC cut-off is on
        bool armed;
        bool flies_mission;     // the vehicle flies the mission, or its return continues with the mission
        bool safety_reason;     // a failsafe, the fence or an automatic return selected the mode
        bool landing_sequence;  // in the landing sequence or on the return path of the mission
        bool failsafe;          // a failsafe is active now
        bool restored;          // the autopilot selected the mode of before again: its owner is not known
        bool on_ground;         // the vehicle waits on the ground
        bool operator_segment;  // the vehicle flies a target of the operator in the present companion segment
    };
    static bool companion_mission_rule(const MissionRule &rule) WARN_IF_UNUSED;
    // the rule now, for a mission write, a clear, an item selection and a
    // jump tag. Main thread, or with the scheduler semaphore held
    bool companion_mission_change_allowed() const WARN_IF_UNUSED;

    // Vortex F-19 (S-125): true if the vehicle is in a state in which the
    // companion can disarm it: on the ground, and a Rover stands. The cut-off
    // and the disarm checks are not a part of it. Main thread, or with the
    // scheduler semaphore held
    bool companion_disarm_allowed() const WARN_IF_UNUSED
    {
        return landed();
    }

    // Vortex F-19 (owner ruling R2): true if the companion segment that
    // runs belongs to a mission that a safety reason flies. The companion
    // gets no control there and nothing flies the segment, so the vehicle
    // ends it and the mission continues. False while companion control is
    // off. Main thread
    bool companion_segment_refused() const WARN_IF_UNUSED;

    // Vortex: true if the vehicle must skip a companion segment at its
    // start, because no fence limits the distance. The station gets a text,
    // at most one in 5 s. False while companion control is off. Main thread
    bool companion_segment_skipped() WARN_IF_UNUSED;

    // Vortex F-19 (owner ruling 2026-12-23): in a GUIDED that the companion
    // selected, the sticks, an RC switch and each aux function do not arm.
    // The station can. A mode selection of the pilot or the station ends
    // this. The first function is the rule, the second is the rule now
    static bool arm_method_rule(bool companion_guided, AP_Arming::Method method) WARN_IF_UNUSED;
    bool arm_method_allowed(AP_Arming::Method method) const WARN_IF_UNUSED;

    // Vortex F-19 (S-123, R2): a fence action in GUIDED (Plane) can leave the
    // vehicle in GUIDED when the fence is set to off. That GUIDED gives no
    // control. True if a selection of the present mode with the reason
    // selected gives the mode a new owner: only the pilot or the station
    static bool person_takes_mode_of_fence(ModeReason present, ModeReason selected) WARN_IF_UNUSED;

    // Vortex F-19 (EC-24): the filter of the RC cut-off switch
    enum class CutoffInput : uint8_t {
        NONE,   // no valid input, or a value between low and high
        LOW,    // a valid low value
        HIGH,   // a high value
    };
    struct CutoffFilter {
        bool on;                // the cut-off
        bool low;               // the last value was low
        uint32_t low_start_ms;  // the first of the low values with no break
    };
    // one more value. HIGH sets the cut-off at once. It goes off after
    // clear_ms of LOW with no break. Returns the cut-off
    static bool cutoff_filter(CutoffFilter &filter, CutoffInput input, uint32_t time_ms, uint32_t clear_ms);

    // ------------------------------------------------------------------
    // Vortex F-19 (S-80): the front door for the companion.
    //
    // Each setpoint function does these steps in this order: the value
    // checks and the limits of the vehicle (INVALID), the control check
    // (CUT_OFF, NOT_READY), the checks from the state of the vehicle, the
    // call of the vehicle, and the record of the result.
    //
    // The caller must hold the scheduler semaphore if it is not the main thread.
    // ------------------------------------------------------------------

    // a flight command. param: see Command. HOLD, TAKEOFF and END_SEGMENT
    // need control. LAND and RTL select a safety mode: the mode rule. With no
    // fence, HOLD, LAND and RTL operate as with a fence
    Result companion_command(Command command, float param = 0.0f) WARN_IF_UNUSED;

    // Vortex F-19: the check of a companion command that does not fly the
    // vehicle (home, fence, servo): CUT_OFF while the RC cut-off is on,
    // NOT_READY in a NAV_SCRIPT_TIME item while the vehicle is armed. It
    // records a refusal. The caller does the value checks first
    Result companion_command_check() WARN_IF_UNUSED;

    // select a flight mode: the mode rule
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

    // record a setpoint or a request that the request check refused: a
    // frame or a value that cannot be converted, a value out of range or
    // above a limit of the vehicle, a target below the altitude floor
    // (why INVALID), a command that is not known (why UNSUPPORTED), or a
    // setpoint that is late (why DENIED).
    // Returns why
    Result companion_malformed(Result why = Result::INVALID);

    // Vortex F-19 (owner ruling S-125): arm or disarm for the companion.
    // An arm is always DENIED: only the pilot or the station arms. A
    // disarm is accepted only when the vehicle is landed, with the disarm
    // checks: it is never forced. CUT_OFF while the RC cut-off is on.
    // Main thread only for a disarm: a different thread uses
    // arm_from_thread().
    Result companion_arm(bool arm) WARN_IF_UNUSED;

    // Any thread. It only sets a flag: the link to the companion stopped.
    // update() acts on it
    void note_link_lost();

    // Vortex F-19 (S-90, S-105): companion control with no RC cut-off
    // channel must not arm, unless the airframe has no RC by design. A
    // cut-off channel that gives no input (no channel, or below 800) also
    // stops the arm.
    // Vortex S-150: an update lease (DDS_UPD_LOCK above 0) also stops the
    // arm, with each method of arming and with companion control off.
    // Returns false and writes the message if the vehicle must not arm.
    // May be called from any thread.
    bool prearm_check(char *failure_msg, uint8_t failure_msg_len) const WARN_IF_UNUSED;

    // ------------------------------------------------------------------
    // Vortex S-150: the update lock. The companion installs an update (OTA)
    // only with a lock: the parameter DDS_UPD_LOCK. While the value is
    // above 0, no source can arm the vehicle, the RC included. The values
    // are in AP_ExternalControl_UpdateLock.
    // - 1 to 1800 is a lease in seconds. update() counts it down in RAM, 1 s
    //   at a time. It does not save each step.
    // - HOLD (30000) has no count and no end by time, also after a restart.
    //   Only a write of 0 ends it.
    // - A write (each value, from each link) starts the count again from
    //   the value, and saves the value. After a reboot, the saved value
    //   thus stops the arm from the boot.
    // - At 0 by time, the vehicle saves 0 and sends "Update lock expired".
    //   A write of 0 sends "Update lock cleared".
    // - While the vehicle is armed there is no lock: a write above 0 becomes
    //   0 in RAM and in storage, with the text "Update lock refused: armed".
    // - A watchdog reset in flight clears the lock at the boot. The
    //   station must be able to arm the vehicle again in the air.
    // ------------------------------------------------------------------

    using UpdateLock = AP_ExternalControl_UpdateLock;

    // the parameter of the lock. The DDS client gives it when it loads
    // its parameters. A build with no DDS has no lock. Main thread only
    void set_update_lock_param(AP_Int16 *param);

    // true while the lock is above 0. May be called from any thread
    bool update_lock_active() const WARN_IF_UNUSED;

    // Vortex: true while a fence limits the distance of the vehicle
    // (AP_ExternalControl_FenceRule), as for the control of the companion.
    // This is the state now, with no filter. Main thread only
    bool fence_limits_distance() const WARN_IF_UNUSED;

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

    // system time in milliseconds; every watchdog timestamp is taken from here
    virtual uint32_t now_ms() const;

    // the limits of the vehicle. The caller gives a struct with no limits.
    // Returns false if the vehicle changed nothing
    virtual bool get_limits(Limits &limits) const WARN_IF_UNUSED;

    // the number of the guided mode, where the companion takes off.
    // Returns false if the vehicle has none
    virtual bool companion_mode(uint8_t &mode) const WARN_IF_UNUSED;

    // true if the vehicle is on the ground. A Rover: true if it stands
    virtual bool landed() const WARN_IF_UNUSED;

    // Vortex: a value that changes with each arm and each disarm
    virtual uint32_t armed_change_ms() const WARN_IF_UNUSED;

    // Vortex: false if the vehicle is on the ground after a landing. A
    // vehicle that has no landing gives true
    virtual bool flies() const
    {
        return !landed();
    }

    // Vortex: true if the vehicle, armed in its mission, waits on the ground
    virtual bool mission_on_ground() const WARN_IF_UNUSED
    {
        return !flies();
    }

    // Vortex: true if the mission can lift the vehicle from the ground when the
    // present companion segment ends
    virtual bool segment_end_can_lift() const WARN_IF_UNUSED
    {
        return true;
    }

    // Vortex: true while the pilot moves a stick that has an effect in the
    // present guided mode, or a stick in a mode of companion_hold_mode()
    virtual bool pilot_moves_vehicle() const
    {
        return false;
    }

    // Vortex: the state of the battery failsafe for the wait
    virtual AP_ExternalControl_LossWait::Battery loss_wait_battery() const WARN_IF_UNUSED;

    // true if a failsafe of the vehicle is active now
    virtual bool failsafe_active() const WARN_IF_UNUSED;

    // Vortex F-18, F-19 (S-124): true for a safety mode of the vehicle,
    // which the companion can select in flight: a land, a return, a hold
    virtual bool companion_safety_mode(uint8_t mode) const WARN_IF_UNUSED
    {
        return false;
    }

    // Vortex: true for a safety mode that holds the vehicle at its place. If
    // the companion selected it and then stops, the wait before the return
    // starts (AP_ExternalControl_LossWait)
    virtual bool companion_hold_mode(uint8_t mode) const WARN_IF_UNUSED
    {
        return false;
    }

    // Vortex F-18: true if the vehicle flies its mission, or if its return
    // can continue with the mission. landing_sequence is then true in the
    // landing sequence or on the return path. The caller gives false for it
    virtual bool flies_mission(bool &landing_sequence) const WARN_IF_UNUSED
    {
        return false;
    }

    // select a flight mode for the companion
    virtual bool set_vehicle_mode(uint8_t mode) WARN_IF_UNUSED;

    // start a takeoff to a height in m
    virtual bool start_takeoff(float alt_m) WARN_IF_UNUSED;

    // Vortex F-19 (EC-02): the end point of the takeoff that
    // start_takeoff() does for this height. The default is a height above
    // home. A vehicle with a different takeoff height overrides it
    virtual bool takeoff_target(float alt_m, Location &loc) const WARN_IF_UNUSED;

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

    // Vortex: the state of the fence now, for AP_ExternalControl_FenceRule.
    // The caller gives a struct with no fence
    virtual void get_fence(AP_ExternalControl_FenceRule::Fence &fence) const;

    // Vortex: true if this vehicle does something at a breach with this
    // FENCE_ACTION
    virtual bool fence_action_acts(int16_t action) const WARN_IF_UNUSED
    {
        return false;
    }

    // Vortex: tell the stations that the companion has no control because no
    // fence limits the distance
    virtual void send_fence_text();

    // Vortex: tell the stations that the vehicle skips a companion segment,
    // because no fence limits the distance
    virtual void send_segment_skip_text();

    // Vortex F-19 (S-126): tell the stations that the companion asks for
    // control. request_control() sends it at most one time in 10 s
    virtual void send_control_request_text();

    // Vortex: tell the stations that the heartbeat of the companion stopped
    // (back false), or that it came back after that text
    virtual void send_silence_text(bool back);

    // Vortex F-19 (owner ruling S-116 with S-106): true while a companion
    // segment of a mission runs: a NAV_GUIDED_ENABLE item in AUTO
    virtual bool in_companion_segment() const WARN_IF_UNUSED
    {
        return false;
    }

    // Vortex F-19 (segment fault): the identity of the companion segment
    // that runs now. It changes at each start of a segment item, also when
    // the next item is again a segment. A new segment is a new start of
    // control: the watchdog forgets the stream of the old segment
    virtual uint32_t companion_segment_id() const WARN_IF_UNUSED
    {
        return 0;
    }

    // Vortex: the time limit of the companion segment that runs now, from
    // its start. 0 if it has none
    virtual uint32_t segment_time_limit_ms() const WARN_IF_UNUSED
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

    // Vortex S-150: the value of the lease parameter in RAM, s. Returns
    // false if the vehicle has no lease parameter
    virtual bool update_lock_get(int16_t &value_s) const WARN_IF_UNUSED;

    // Vortex S-150: set the lease parameter in RAM, and in storage if save
    // is true
    virtual void update_lock_set(int16_t value_s, bool save);

    // Vortex S-150: true if this boot is a watchdog reset of an armed vehicle
    virtual bool restart_in_flight() const WARN_IF_UNUSED;

    // Vortex S-150: the lease at the boot, before an arm is possible
    void update_lock_boot();

    // Vortex S-150: tell the stations what occurred to the lock
    enum class UpdateLockText : uint8_t {
        EXPIRED,        // the lease ended by time
        CLEARED,        // a write of 0, or a watchdog reset in flight
        REFUSED_ARMED,  // a write of a lock while the vehicle is armed
    };
    virtual void send_update_lock_text(UpdateLockText text);

private:
    static AP_ExternalControl *singleton;

    // read the RC cut-off switch into ctrl.cutoff. Returns the new state
    bool sample_cutoff();

    // Vortex: read the fence into ctrl.fence. Returns true while a fence
    // limits the distance
    bool sample_fence();

    // Vortex: a setpoint or a command was refused. Tell it to the stations if
    // the cause is the fence and there was no text
    void note_fence_refusal();

    // Vortex: true if only the fence refuses the control
    bool only_fence_refuses() const WARN_IF_UNUSED;

    // the inputs of the mode rule from the state of the vehicle now. mode
    // and reason are the present mode. The inputs of the request are false
    ModeRule mode_rule_state(uint8_t mode, ModeReason reason) const WARN_IF_UNUSED;

    // the inputs of the mission rule from the state of the vehicle now.
    // reason is the reason of the present mode
    MissionRule mission_rule_state(ModeReason reason) const WARN_IF_UNUSED;

    // Vortex F-19 (R2): false if a safety reason selected the present mode
    // or flies the mission. reason is the reason of the present mode. The
    // RC cut-off is not a part of it
    bool mode_permits_control(ModeReason reason) const WARN_IF_UNUSED;

    // return true if the RC cut-off switch is locking the companion out
    bool rc_cutoff_active() const;

    // the start and the end of control. It reads the vehicle now and
    // returns true if the companion is in control. It calls hold() when
    // the RC cut-off or the fence ends control while the vehicle follows the
    // companion
    bool refresh_control();

    // the reason of an end of control
    // safety_mode: the vehicle stays in GUIDED or in the segment, but it
    // belongs to a safety reason now
    ControlReason end_reason(bool armed, bool cutoff, bool segment_ended, bool safety_mode, ModeReason mode_reason) const;

    // set the reason of the status. Must be called with the semaphore held
    void set_reason_locked(ControlReason reason);

    // carry out the configured loss action
    // smart: the return can use the way of before
    // holds: the present mode holds the vehicle, with no call of hold()
    void do_loss_action(LossAction action, const char *cause, bool smart = true, bool holds = false);

    // Vortex: what starts the loss action. With the last two the vehicle holds
    // already
    enum class LossCause : uint8_t {
        COMPANION,          // the companion was in control and stopped
        FENCE,              // the fence went off
        OWN_HOLD,           // the companion stopped in the hold that it selected itself
    };

    // Vortex: the loss action, or the start of the wait before the return
    void start_loss_action(LossAction action, LossCause loss_cause);

    // Vortex: true if a loss starts the wait before the return. Must be called
    // with the semaphore held
    bool loss_waits_locked() const WARN_IF_UNUSED;

    // Vortex: a stick in the hold that the companion selected itself is an act
    // of a person. Main thread
    void watch_own_hold();

    // Vortex: must be called with the semaphore held
    bool wait_mode_agrees_locked() const WARN_IF_UNUSED;
    void note_person_locked(bool takes_flight);

    // Vortex: one step of the wait before the return. Main thread
    void update_loss_wait();

    // Vortex: the return at the end of the wait. Main thread
    void do_wait_return(bool battery_low, bool holds);

    // Vortex: a call of the vehicle by this class gives no target of a person
    // (note_guided_target()), and it does not end the control of the companion.
    // The target of a station cannot come between: the caller is the main
    // thread, or it holds the scheduler semaphore
    class OwnCall
    {
    public:
        explicit OwnCall(AP_ExternalControl &_ext) : ext(_ext)
        {
            WITH_SEMAPHORE(ext.sem);
            own_call = ext.ctrl.own_call;
            ext.ctrl.own_call = true;
        }
        ~OwnCall()
        {
            WITH_SEMAPHORE(ext.sem);
            ext.ctrl.own_call = own_call;
        }
        CLASS_NO_COPY(OwnCall);
    private:
        AP_ExternalControl &ext;
        bool own_call;
    };

    // Vortex: the place in the flight where a target of the operator came. The
    // target is valid only there: not after a mode change, a new arm or a
    // different segment
    struct TargetPlace {
        uint32_t mode_entries;
        uint32_t armed_ms;
        uint32_t segment_id;    // 0 outside of a segment
    };

    // Vortex: read the vehicle now. The caller has no semaphore
    TargetPlace target_place() const WARN_IF_UNUSED;

    // Vortex: true while a target of the operator refuses the control of the
    // companion. place is the place now. Must be called with the semaphore held
    bool operator_refuses_locked(const TargetPlace &place) const WARN_IF_UNUSED;

    // Vortex: true if the last target of the operator came at this place. Must
    // be called with the semaphore held
    bool at_operator_place_locked(const TargetPlace &place) const WARN_IF_UNUSED;

    // true if no valid heartbeat came in the heartbeat time limit since
    // the start of control. Must be called with the semaphore held
    bool heartbeat_expired_locked(uint32_t time_ms) const WARN_IF_UNUSED;

    // carry out an arming request queued by another thread
    void run_arm_request();

    // Vortex S-150: the count of the update lease. Main thread only
    void update_lock_update();

    // the control check of a setpoint or a flight command: CUT_OFF,
    // NOT_READY or ACCEPTED. It records a refusal
    Result control_check() WARN_IF_UNUSED;

    // why the vehicle refused a setpoint: NOT_READY or DENIED
    Result refusal_reason() const;

    // record a result and return it
    Result finish(Result result, SetpointType type, bool streaming);

    // Vortex F-19 (script item fault, S-116): true in a NAV_SCRIPT_TIME
    // item of a mission while the vehicle is armed. The script has the
    // control there
    bool script_has_control() const WARN_IF_UNUSED;

    // the takeoff command of the companion
    Result takeoff_command(float alt_m);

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

    // Vortex: the time limits that operate. Must be called with the
    // semaphore held
    uint32_t setpoint_limit_ms() const
    {
        return AP_ExternalControl_TimeLimit::setpoint_ms(config.setpoint_timeout_ms);
    }
    uint32_t heartbeat_limit_ms() const
    {
        return AP_ExternalControl_TimeLimit::heartbeat_ms(config.heartbeat_timeout_ms);
    }

    mutable HAL_Semaphore sem;

    Config config {
        .setpoint_timeout_ms = AP_ExternalControl_TimeLimit::SETPOINT_DEFAULT_MS,
        .heartbeat_timeout_ms = AP_ExternalControl_TimeLimit::HEARTBEAT_DEFAULT_MS,
        .loss_action = LossAction::HOLD,
        .loss_wait_s = 0,
        .rc_cutoff_channel = 0,
        .companion_enabled = false,
        .companion_running = false,
        .no_rc_by_design = false,
        .alt_min_m = 2.0f,
    };

    // Vortex: the wait before the return after a loss, guarded by sem
    AP_ExternalControl_LossWait loss_wait;

    // Vortex: the texts about a companion that is silent, guarded by sem
    AP_ExternalControl_Silence silence;

    // an arming request from another thread, guarded by sem
    struct {
        bool pending;       // queued by the other thread
        bool started;       // taken up by the main thread
        bool done;          // result is valid
        bool arm;
        bool result;
        uint8_t id;         // the number of the request: a result goes only to the request that it is for
    } arm_request {};

    struct {
        bool in_control;            // the companion was in control at the last refresh
        bool lost;                  // the loss action ran. It ends at the next heartbeat, at a disarm, or when a person selects GUIDED or a segment again
        bool reported_cutoff;       // the RC cut-off at the last refresh
        bool was_in_mode;           // the last refresh saw a mode where the companion can have control
        bool segment;               // a companion segment ran at the last refresh
        uint32_t segment_id;        // companion_segment_id() at the last refresh
        uint32_t segment_limit_ms;  // Vortex: segment_time_limit_ms() at the last refresh, 0 outside of a segment
        uint8_t mode;               // the flight mode at the last refresh
        ModeReason mode_reason;     // the reason of that flight mode
        uint32_t mode_entries;      // Vortex: the entries into a flight mode since the boot
        uint32_t seen_entries;      // Vortex: mode_entries at the last refresh
        uint32_t armed_ms;          // Vortex: armed_change_ms() at the last refresh
        bool was_armed;             // the vehicle was armed at the last refresh
        bool mode_since_arm;        // that flight mode was selected after the arm
        ControlReason reason;
        SetpointType setpoint_type;
        Result last_result;
        bool streaming;             // the last accepted setpoint must be refreshed
        bool have_setpoint;         // a setpoint has been accepted since boot
        bool following;             // the vehicle is acting on something the companion commanded
        bool own_call;              // Vortex: this class calls the vehicle now (OwnCall)
        bool operator_target;       // Vortex: a target of the station or of a script refuses the control
        bool operator_flies;        // Vortex: the vehicle has a target of the station or of a script. A person who selects GUIDED does not end it
        TargetPlace operator_place; // Vortex: where that target came
        bool guided_again;          // Vortex: a person selected GUIDED after that target. The next run gives the control back
        bool heartbeat_seen;
        bool present;               // the companion showed itself in this control: a heartbeat, or an accepted setpoint or command
        uint32_t last_setpoint_ms;
        uint32_t last_heartbeat_ms;
        uint32_t watch_ms;          // the time base of the heartbeat watchdog: the start of control, the first setpoint in it or the last heartbeat
        uint32_t last_counter;
        uint32_t accepted_count;
        uint32_t rejected_count;
        uint16_t change_count;
        bool link_lost_event;       // set by a different thread, update() acts on it
        bool request_text_sent;
        uint32_t request_text_ms;
        CutoffFilter cutoff;        // the RC cut-off, with hysteresis and the clear time
        CutoffFilter fence;         // Vortex: a fence limits the distance. On at once, off after FENCE_OFF_MS
        bool fence_refuses;         // Vortex: at the last refresh only the fence refused the control
        bool fence_text_due;        // Vortex: the stations did not get the text for it
        uint32_t fence_refuse_ms;   // Vortex: since this time only the fence refuses the control. A new segment starts it again
        bool fence_end_done;        // Vortex: the loss action for it ran
        bool skip_text_sent;        // Vortex: the time below is valid
        uint32_t skip_text_ms;      // Vortex: the last text about a skipped segment
        bool person;                // Vortex: a person acted. Each run in a wait clears it
        bool person_since_loss;     // Vortex: a person acted since the companion was lost
        bool person_flies;          // Vortex: a person acted after the last mode entry and after the last accepted setpoint or command
        bool fence_wait_due;        // Vortex: the fence ended a flight of the companion in GUIDED. update() starts the wait
        bool own_hold;              // Vortex: the companion selected the present mode itself, and the mode holds
        bool own_hold_lost;         // Vortex: the silence in it was examined. The next heartbeat clears it
        bool wait_own_hold;         // Vortex: the wait belongs to that hold
        bool wait_again;            // Vortex: the wait belongs to the hold after a lost position (start_loss_wait_again())
        bool stick;                 // Vortex: a stick is out of its centre in that hold, since stick_ms
        uint32_t stick_ms;
        bool segment_loss_due;      // Vortex: a segment started with a lost companion. It did not get its loss action
        bool companion_acted;       // Vortex: the vehicle accepted a setpoint or a command of the companion. Each run in a wait clears it
        uint32_t wait_entry;        // Vortex: mode_entries at the start of the wait
        bool wait_returns;          // Vortex: the wait gave a return
        uint32_t return_entry;      // Vortex: mode_entries after the start of this return
        bool wait_segment;          // Vortex: the segment in which the wait started
        uint32_t wait_segment_id;
    } ctrl {};

    // Vortex S-150: the lease parameter, from the DDS client
    AP_Int16 *update_lock_param = nullptr;

    // Vortex S-150: the count of the update lease. Main thread only
    struct {
        bool started;               // the first count read the value of the boot
        int16_t seen;               // the value at the last count, s
        uint32_t step_ms;           // the time of the last step of 1 s
    } update_lock {};
};


namespace AP
{
AP_ExternalControl *externalcontrol();
};

#endif // AP_EXTERNAL_CONTROL_ENABLED
