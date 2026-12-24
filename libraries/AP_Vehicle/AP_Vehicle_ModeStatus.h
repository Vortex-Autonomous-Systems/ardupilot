/*
  Vortex CR-0022: why the vehicle is in its mode, and which failsafes are
  active. The values go to the station and to the companion as VX_MODE,
  VX_FSAFE, VX_FWAIT and VX_RETURN (NAMED_VALUE_INT, GCS_Companion.cpp).

  The numbers of the classes and of the bits are a contract: the interface
  autopilot-mavlink-profile. Do not change a number, and do not use a number
  again.

  Each ModeReason needs a class: a new one does not compile without a row in
  classify(). Then add its row to tests/test_mode_status.cpp.

  The class uses only its arguments, so that a unit test can prove it. It has
  no semaphore: use it in the main thread or with the scheduler semaphore, as
  set_mode().
 */
#pragma once

#include <stdint.h>
#include "ModeReason.h"

class AP_Vehicle_ModeStatus
{
public:
    // the class of the reason: bits 0 to 7 of VX_MODE
    enum class Class : uint8_t {
        NONE = 0,               // the start of the autopilot
        BATTERY_LOW = 1,
        BATTERY_CRITICAL = 2,
        FENCE = 3,
        NAVIGATION = 4,
        RC_LOST = 5,
        STATION_LINK_LOST = 6,
        PILOT_STICK = 7,
        PILOT_SWITCH = 8,
        STATION_COMMAND = 9,
        COMPANION = 10,
        MISSION = 11,
        SCRIPT = 12,
        TERRAIN = 13,
        OTHER = 14,
        AVOIDANCE = 15,
        CONTINUES = 254,        // never sent: the autopilot continues its action, the class stays
        UNKNOWN = 255,
    };

    // the state of the vehicle
    struct Vehicle {
        uint8_t mode;               // the number of the present mode
        ModeReason reason;          // the reason that the vehicle keeps for it
        uint8_t failsafes;          // the active failsafes, as bits
        bool link_failsafe;         // ModeReason::FAILSAFE is a lost link (Rover), and not the lost companion
        uint16_t fence_wait_s;      // the time to the return after a fence stop, 0 for no wait
        bool landing_target_lost;   // ModeReason::FAILSAFE is the return after a lost landing target (Copter)
        int32_t return_value;       // the state of the return around obstacles, 0 for none
        uint32_t return_start_ms;   // the start of that state

        void set_failsafe(Class c, bool active)
        {
            if (active) {
                failsafes |= bit(c);
            }
        }
    };

    // The bit of a failsafe in VX_FSAFE, 0 for a class that is not a failsafe
    static uint8_t bit(Class c)
    {
        switch (c) {
        case Class::BATTERY_LOW:
        case Class::BATTERY_CRITICAL:
        case Class::FENCE:
        case Class::NAVIGATION:
        case Class::RC_LOST:
        case Class::STATION_LINK_LOST:
            return uint8_t(1U << (uint8_t(c) - 1U));
        case Class::TERRAIN:
            return 1U << 6;
        default:
            break;
        }
        return 0;
    }

    // Call it regularly, and at the start of each set_mode(): it takes the
    // mode and the reason of the vehicle. The call in set_mode() is
    // necessary: a mode can select a different mode when it starts
    void update(uint32_t now_ms, const Vehicle &v)
    {
        failsafes = v.failsafes;
        fence_wait_s = v.fence_wait_s;
        obstacle_return = v.return_value;
        obstacle_return_ms = v.return_start_ms;
        if (!started) {
            started = true;
            mode = v.mode;
            mode_before = v.mode;
            reason = v.reason;
            seen_reason = v.reason;
            start_ms = now_ms;
            return;
        }
        if (v.mode != mode || v.reason != seen_reason) {
            note(now_ms, v, v.reason);
            return;
        }
        if (reason == ModeReason::BATTERY_FAILSAFE) {
            // the critical level can come with no new mode and no new reason
            note(now_ms, v, reason);
        }
    }

    // A source selected the present mode, for a reason that the vehicle does
    // not keep
    void note(uint32_t now_ms, const Vehicle &v, ModeReason new_reason)
    {
        const bool mode_changed = v.mode != mode;
        if (mode_changed) {
            mode_before = mode;
            mode = v.mode;
        }
        seen_reason = v.reason;
        reason = new_reason;

        const Class c = classify(new_reason, v);
        if (!replaces(c, mode_changed)) {
            return;
        }
        if (c == Class::NONE) {
            // the start of the autopilot: there is no mode before
            mode_before = mode;
        }
        present = c;
        start_ms = now_ms;
    }

    // false until the first update(): there is nothing to send
    bool valid() const { return started; }

    // VX_MODE. Bit 31 is 0
    int32_t mode_value() const
    {
        return int32_t(uint32_t(present) |
                       (uint32_t(mode_before) << 8) |
                       (uint32_t(mode) << 16) |
                       ((uint32_t(reason) & 0x7FU) << 24));
    }

    // the start of the reason: time_boot_ms of VX_MODE
    uint32_t mode_start_ms() const { return start_ms; }

    // VX_FSAFE
    int32_t failsafe_value() const { return failsafes & 0x7F; }

    // VX_FWAIT
    int32_t fence_wait_value() const { return fence_wait_s; }

    // VX_RETURN and its time_boot_ms. AC_Avoid_Return makes the value
    int32_t return_value() const { return obstacle_return; }
    uint32_t return_start_ms() const { return obstacle_return_ms; }

    /*
      The rate of one value on one link: at once at a change, with 100 ms or
      more between two sends, and 1 Hz always
     */
    class Repeat
    {
    public:
        bool due(uint32_t now_ms, int32_t value, uint32_t stamp_ms) const
        {
            const uint32_t since_ms = now_ms - last_ms;
            const bool changed = value != last_value || stamp_ms != last_stamp_ms;
            return (changed && since_ms >= 100) || since_ms >= 1000;
        }
        void sent(uint32_t now_ms, int32_t value, uint32_t stamp_ms)
        {
            last_ms = now_ms;
            last_value = value;
            last_stamp_ms = stamp_ms;
        }
        // true if the last value was not 0. No send before gives false
        bool sent_nonzero() const { return last_value > 0; }

    private:
        uint32_t last_ms = 0;
        uint32_t last_stamp_ms = 0;
        int32_t last_value = -1;    // no value is negative
    };

private:
    static Class classify(ModeReason r, const Vehicle &v)
    {
        switch (r) {
        case ModeReason::INITIALISED:
        case ModeReason::STARTUP:
            return Class::NONE;

        case ModeReason::BATTERY_FAILSAFE:
            // the low and the critical level have the same reason
            return (v.failsafes & bit(Class::BATTERY_CRITICAL)) != 0 ? Class::BATTERY_CRITICAL : Class::BATTERY_LOW;

        case ModeReason::FENCE_BREACHED:
            return Class::FENCE;

        case ModeReason::EKF_FAILSAFE:
        case ModeReason::GPS_GLITCH:
        case ModeReason::DEADRECKON_FAILSAFE:
            return Class::NAVIGATION;

        case ModeReason::TERRAIN_FAILSAFE:
            return Class::TERRAIN;

        case ModeReason::RADIO_FAILSAFE:
            return Class::RC_LOST;

        case ModeReason::GCS_FAILSAFE:
            return Class::STATION_LINK_LOST;

        case ModeReason::FAILSAFE:
            if (v.landing_target_lost) {
                // the autopilot itself: the companion did not select this return
                return Class::OTHER;
            }
            if (!v.link_failsafe) {
                // the loss action of the companion control (AP_ExternalControl)
                return Class::COMPANION;
            }
            return lost_link(v);

        case ModeReason::MODE_TAKEOFF_FAILSAFE:
            // Plane does the failsafe of a lost link after the takeoff
            return lost_link(v);

        case ModeReason::THROTTLE_LAND_ESCAPE:
            return Class::PILOT_STICK;

        case ModeReason::RC_COMMAND:
        case ModeReason::AUX_FUNCTION:
        case ModeReason::TOY_MODE:
        case ModeReason::FRSKY_COMMAND:
            return Class::PILOT_SWITCH;

        case ModeReason::GCS_COMMAND:
            return Class::STATION_COMMAND;

        case ModeReason::DDS_COMMAND:
        case ModeReason::COMPANION_COMMAND:
            return Class::COMPANION;

        case ModeReason::MISSION_END:
        case ModeReason::MISSION_CMD:
        case ModeReason::AUTO_RTL_EXIT:
            return Class::MISSION;

        case ModeReason::SCRIPTING:
            return Class::SCRIPT;

        case ModeReason::AVOIDANCE:
            return Class::AVOIDANCE;

        // the next part of a return or of a landing. FENCE_REENABLE is the
        // mode of a fence action after the fence was set to off
        case ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL:
        case ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND:
        case ModeReason::QRTL_INSTEAD_OF_RTL:
        case ModeReason::QLAND_INSTEAD_OF_RTL:
        case ModeReason::LOITER_ALT_REACHED_QLAND:
        case ModeReason::LOITER_ALT_IN_VTOL:
        case ModeReason::FENCE_REENABLE:
            return Class::CONTINUES;

        // the autopilot itself. The three reasons of a restored mode are
        // here: the failsafe or the avoidance is at its end
        case ModeReason::AVOIDANCE_RECOVERY:
        case ModeReason::RADIO_FAILSAFE_RECOVERY:
        case ModeReason::FENCE_RETURN_PREVIOUS_MODE:
        case ModeReason::BRAKE_TIMEOUT:
        case ModeReason::FLIP_COMPLETE:
        case ModeReason::THROW_COMPLETE:
        case ModeReason::TERMINATE:
        case ModeReason::CRASH_FAILSAFE:
        case ModeReason::SOARING_FBW_B_WITH_MOTOR_RUNNING:
        case ModeReason::SOARING_THERMAL_DETECTED:
        case ModeReason::SOARING_THERMAL_ESTIMATE_DETERIORATED:
        case ModeReason::SOARING_ALT_TOO_HIGH:
        case ModeReason::SOARING_ALT_TOO_LOW:
        case ModeReason::SOARING_DRIFT_EXCEEDED:
        case ModeReason::VTOL_FAILED_TRANSITION:
        case ModeReason::VTOL_FAILED_TAKEOFF:
        case ModeReason::SURFACE_COMPLETE:
        case ModeReason::BAD_DEPTH:
        case ModeReason::LEAK_FAILSAFE:
        case ModeReason::SERVOTEST:
        case ModeReason::UNAVAILABLE:
        case ModeReason::AUTOROTATION_START:
        case ModeReason::AUTOROTATION_BAILOUT:
        case ModeReason::FIXED_WING_AUTOLAND:
            return Class::OTHER;

        case ModeReason::UNKNOWN:
            break;
        }
        // no default above: the compiler finds a new ModeReason
        return Class::UNKNOWN;
    }

    static Class lost_link(const Vehicle &v)
    {
        return (v.failsafes & bit(Class::RC_LOST)) != 0 ? Class::RC_LOST : Class::STATION_LINK_LOST;
    }

    // the more serious failsafe has the higher number, 0 is not a failsafe
    static uint8_t severity(Class c)
    {
        switch (c) {
        case Class::BATTERY_CRITICAL:
            return 7;
        case Class::BATTERY_LOW:
            return 6;
        case Class::FENCE:
            return 5;
        case Class::NAVIGATION:
            return 4;
        case Class::TERRAIN:
            return 3;
        case Class::RC_LOST:
            return 2;
        case Class::STATION_LINK_LOST:
            return 1;
        default:
            break;
        }
        return 0;
    }

    // true if a new reason of class c replaces the present class
    bool replaces(Class c, bool mode_changed) const
    {
        if (c == Class::CONTINUES) {
            return false;
        }
        if (severity(c) == 0) {
            // a person, a command, the companion, the mission, a script or
            // the autopilot: only with a real mode change
            return mode_changed;
        }
        if (severity(c) != severity(present)) {
            // The failsafe that changes the mode is the reason of the mode.
            // An example is a landing of the EKF failsafe in the wait at a
            // fence: it is not the return after the wait. In the same mode
            // the more serious failsafe is the reason
            return mode_changed || severity(c) > severity(present);
        }
        return false;
    }

    bool started = false;
    Class present = Class::NONE;
    uint8_t mode = 0;
    uint8_t mode_before = 0;
    ModeReason reason = ModeReason::UNKNOWN;        // the last reason, for bits 24 to 30
    ModeReason seen_reason = ModeReason::UNKNOWN;   // the last reason that the vehicle kept
    uint32_t start_ms = 0;
    uint8_t failsafes = 0;
    uint16_t fence_wait_s = 0;
    int32_t obstacle_return = 0;
    uint32_t obstacle_return_ms = 0;
};
