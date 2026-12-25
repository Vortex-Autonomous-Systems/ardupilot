#pragma once

#include <stdint.h>

#include <AP_Vehicle/ModeReason.h>

/*
  Vortex (owner ruling of 2026-12-25): the throttle stick in a mode that no
  person selected.

  In a mode such as LOITER the stick gives the climb rate. If the companion
  selects this mode, the stick can be at each place, because it had no effect
  before. Thus:
  - After an entry by the companion, the climb rate is 0 until the stick was in
    the middle zone one time. Then the pilot has the normal control. A stick that
    goes from one side to the other side between two samples was in the middle.
  - With no valid RC input the climb rate is 0 for the full time of this entry.
  - The same applies to an entry by the autopilot (the avoidance, a script, the
    EKF failsafe, the end of a failsafe), if the stick did not fly the vehicle in
    the mode before. If it did, the present state continues.
  - A pilot or a station that selects a mode, also the same mode, gets the normal
    stick at once.
  - After an EKF failsafe the vehicle can drift, because it has no position. With
    no valid RC input nobody can stop that. There the vehicle keeps its own rule
    for no RC input (QuadPlane: a slow descent).

  The class uses only its arguments, so that a unit test can prove it. Use it only
  in the main thread, or with the semaphore of the scheduler.
 */
class AP_ExternalControl_ClimbStick
{
public:
    // the text for the pilot comes when the stick has no effect for this time
    static constexpr uint32_t TEXT_AFTER_MS = 3000;

    static const char *text()
    {
        return "Throttle ignored: move the stick to the middle";
    }

    // a person selected the mode: the stick acts at once
    static bool acts_at_once(ModeReason reason)
    {
        return mode_reason_is_selected(reason) && !mode_reason_is_companion(reason);
    }

    // the vehicle changed its mode. stick_flew: the stick gave the climb or the
    // thrust in the mode before
    void mode_entry(ModeReason reason, bool armed, bool stick_flew)
    {
        if (!armed || acts_at_once(reason)) {
            held = false;
            return;
        }
        drifts = reason == ModeReason::EKF_FAILSAFE;
        if (stick_flew && !mode_reason_is_companion(reason)) {
            return;
        }
        held = true;
        centred = false;
        told = false;
        forget_stick();
    }

    // the present mode was selected again
    void same_mode(ModeReason reason)
    {
        if (acts_at_once(reason)) {
            held = false;
        }
    }

    // the climb rate for the vehicle. stick_rate: the climb rate that the stick
    // demands, 0 in the middle zone. With no valid RC input it is the climb rate
    // that the vehicle uses for that case
    float climb_rate(bool armed, bool rc_valid, float stick_rate, uint32_t now_ms)
    {
        if (!armed) {
            held = false;
        }
        if (!held) {
            return stick_rate;
        }
        if (!rc_valid) {
            forget_stick();
            return drifts ? stick_rate : 0.0f;
        }
        const Side now = stick_rate < 0.0f ? Side::BELOW : (stick_rate > 0.0f ? Side::ABOVE : Side::MIDDLE);
        if (now == Side::MIDDLE || (side != Side::UNKNOWN && now != side)) {
            centred = true;
        }
        if (side == Side::UNKNOWN) {
            ignored_ms = now_ms;
        }
        side = now;
        return centred ? stick_rate : 0.0f;
    }

    // the stick has no effect now
    bool ignored() const
    {
        return held && !centred;
    }

    // true one time for each entry: tell the pilot
    bool text_due(uint32_t now_ms)
    {
        if (!ignored() || told || side == Side::UNKNOWN || now_ms - ignored_ms < TEXT_AFTER_MS) {
            return false;
        }
        told = true;
        return true;
    }

private:
    enum class Side : uint8_t {
        UNKNOWN,
        BELOW,
        MIDDLE,
        ABOVE,
    };

    void forget_stick()
    {
        side = Side::UNKNOWN;
    }

    bool held = false;              // no person selected the mode
    bool centred = false;           // the stick was in the middle since the entry
    bool told = false;
    bool drifts = false;            // the EKF failsafe selected the mode
    Side side = Side::UNKNOWN;      // the last valid sample since the entry
    uint32_t ignored_ms = 0;        // the first valid sample
};
