#pragma once

#include <stdint.h>

/*
  Vortex: the rules for Remote ID in flight. Owner ruling of 2026-12-24: a
  failure of Remote ID in flight gives a warning only. This class gives the
  texts for the station and the pilot, and the arm after a restart in flight.
  Nothing here changes the mode.

  The class uses only its arguments, so that a unit test can prove it. Use it
  in the main loop only: it has no semaphore.
 */
class AP_OpenDroneID_Rules
{
public:
    // The age of the data at which its source is lost. The arming check is
    // stricter: 3 s
    static constexpr uint32_t LOST_MS = 5000;

    // the shortest time between two texts
    static constexpr uint32_t TEXT_SPACING_MS = 5000;

    // The faults that stay give their texts again after this time. A shorter
    // time hides the other texts from the pilot
    static constexpr uint32_t TEXT_REPEAT_MS = 30000;

    // the faults, one bit each. The lowest bit has the first text
    enum Fault : uint8_t {
        NOT_STARTED          = (1U << 0),   // DID_ENABLE changed after the boot
        MODULE_LOST          = (1U << 1),   // no status from the module that sends the radio signal
        MODULE_ERROR         = (1U << 2),   // the module reports an error
        OPERATOR_LOST        = (1U << 3),   // no operator location from the station
        NO_OPERATOR_POSITION = (1U << 4),   // the station gives the position zero
        NO_ID                = (1U << 5),   // the station gives no aircraft ID
        NO_VEHICLE_POSITION  = (1U << 6),   // no good position of the aircraft in flight
        PERMANENT_ID         = (1U << 7),   // DID_OPTIONS bit 2, which this firmware refuses
    };

    // the text that comes now: a fault, or one of these
    static constexpr uint8_t NO_TEXT = 0;
    static constexpr uint8_t ALL_GOOD = 0xFF;   // there was a fault text, and no fault stays

    struct State {
        bool started;               // the function started at the boot
        bool armed;
        uint32_t module_age_ms;     // since the last status of the module, else since the boot
        bool module_good;           // the module permits an arm, or it gave no status
        uint32_t operator_age_ms;   // since the last operator location, else since the boot
        bool operator_seen;         // an operator location came after the boot
        bool operator_position;     // the operator location is not zero
        bool have_id;               // there is an aircraft ID
        bool vehicle_position;      // the position of the aircraft is good for Remote ID
        bool permanent_id;          // a person asked for the permanent ID
    };

    // the faults of a state
    static uint8_t faults(const State &s)
    {
        if (!s.started) {
            // nothing operates: the other faults tell nothing new
            return NOT_STARTED;
        }
        uint8_t mask = 0;
        if (s.module_age_ms > LOST_MS) {
            mask |= MODULE_LOST;
        } else if (!s.module_good) {
            mask |= MODULE_ERROR;
        }
        if (s.operator_age_ms > LOST_MS) {
            mask |= OPERATOR_LOST;
        } else if (s.operator_seen) {
            if (!s.operator_position) {
                mask |= NO_OPERATOR_POSITION;
            }
            if (!s.have_id) {
                mask |= NO_ID;
            }
        }
        if (s.armed && !s.vehicle_position) {
            // on the ground the GPS check of the arm tells it
            mask |= NO_VEHICLE_POSITION;
        }
        if (!s.armed && s.permanent_id) {
            mask |= PERMANENT_ID;
        }
        return mask;
    }

    // The text that comes now. Call it regularly: each call that does not
    // give NO_TEXT is one text
    uint8_t next_text(uint32_t now_ms, const State &s)
    {
        const uint8_t present = faults(s);
        // a fault that ends and comes again is a new fault
        told &= present;
        if (s.armed && !was_armed) {
            // the pilot gets each fault again at the arm
            told = 0;
        }
        was_armed = s.armed;

        const uint32_t quiet_ms = now_ms - last_text_ms;
        if (text_came && quiet_ms < TEXT_SPACING_MS) {
            return NO_TEXT;
        }
        if (present == 0) {
            if (!fault_open) {
                return NO_TEXT;
            }
            fault_open = false;
            last_text_ms = now_ms;
            return ALL_GOOD;
        }
        uint8_t fresh = uint8_t(present & ~told);
        if (fresh == 0) {
            if (quiet_ms < TEXT_REPEAT_MS) {
                return NO_TEXT;
            }
            told = 0;
            fresh = present;
        }
        // the lowest bit
        const uint8_t fault = uint8_t(fresh & (~fresh + 1U));
        told |= fault;
        fault_open = true;
        text_came = true;
        last_text_ms = now_ms;
        return fault;
    }

    // Call it regularly. The flight after a restart ends when the vehicle
    // lands. A disarm in the air is not a landing. After each arm the land
    // detector starts with "landed", also in the air. Thus only a flight since
    // the last arm can end with a landing
    void update_flight(bool armed, bool flies)
    {
        if (!armed) {
            flew = false;
            return;
        }
        if (flies) {
            flew = true;
        } else if (flew) {
            landed = true;
        }
    }

    // S-150: after a watchdog reset in flight the motors are stopped, and the
    // data of Remote ID is lost. The aircraft is more important than the
    // message: the arm needs no data until it lands. restart_in_flight: this
    // boot is a watchdog reset of an armed vehicle
    bool arm_needs_no_data(bool restart_in_flight) const
    {
        return restart_in_flight && !landed;
    }

private:
    uint8_t told = 0;               // the faults that had their text
    bool fault_open = false;        // a fault had a text, and ALL_GOOD did not come after it
    bool text_came = false;         // last_text_ms is the time of a text
    bool was_armed = false;
    uint32_t last_text_ms = 0;
    bool flew = false;              // the vehicle flew since the last arm
    bool landed = false;            // and then it landed
};
