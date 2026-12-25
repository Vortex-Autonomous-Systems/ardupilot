/*
  Vortex: does the vehicle know its position? The texts for the operator, and
  VX_POS (NAMED_VALUE_INT, GCS_Companion.cpp) for a program.

  1. The estimator moved the horizontal position in one step: "Position moved
     200 m".
  2. The position is only an estimate, because no measurement comes: "Position
     only estimated", then "Position measured again".
  3. The backup estimator is active: "Backup estimator active: DCM", then
     "EKF3 active again".

  The texts come only while the vehicle is armed. The numbers of the bits are a
  contract: the interface autopilot-mavlink-profile. Do not change a number, and
  do not use a number again.

  The class uses only its arguments, so that a unit test can prove it. It has no
  semaphore: use it in the main thread or with the scheduler semaphore.
 */
#pragma once

#include <stdint.h>
#include <AP_Math/vector2.h>

class AP_Vehicle_PositionWatch
{
public:
    /*
      A smaller step gives no text. The position of a GPS receiver with no
      correction data has an error of 8 m or less in 95 % of the time (GPS
      standard positioning service, the average of the world). The usual steps
      are smaller: a different receiver, a different lane of the EKF, and the
      first measurement after a short loss.
     */
    static constexpr float STEP_LIMIT_M = 10.0f;

    /*
      The steps count together until no step comes for this time. The EKF
      refuses a measurement for 10 s (posRetryTimeUseVel_ms) before it resets
      its position. This is also the time between two texts, and the time of
      the bit in VX_POS
     */
    static constexpr uint32_t STEP_TIME_MS = 10000;

    // the time between two warnings of one type, as the warning of the EKF check
    static constexpr uint32_t WARNING_SPACING_MS = 30000;

    // The state must be good for this time, before the end text comes. A GPS
    // gives 10 measurements in this time at the lowest permitted rate of 5 Hz
    static constexpr uint32_t GOOD_TIME_MS = 2000;

    // the bits of VX_POS
    static constexpr uint8_t BIT_ESTIMATED = 1U << 0;   // the active estimator uses no measurement of the position
    static constexpr uint8_t BIT_MOVED = 1U << 1;       // a step of the position in the last STEP_TIME_MS
    static constexpr uint8_t BIT_NOT_EKF3 = 1U << 2;    // a different estimator than EKF3 is active

    struct Input {
        bool armed;
        bool measured;          // the active estimator uses measurements of the position
        bool not_measured;      // it knows that it uses none. The two are false if it does not know
        bool backup;            // the active estimator is not the configured one
        bool ekf3;              // EKF3 is the active estimator
        Vector2f step_sum;      // the sum of all steps since the start, in m
        uint16_t step_count;    // the number of the steps in it
    };

    // the texts that are due now
    struct Texts {
        uint16_t moved_m;       // 0 for no text
        bool estimated;
        bool measured_again;
        bool backup;
        bool backup_end;
    };

    // call it regularly, at 10 Hz
    Texts update(uint32_t now_ms, const Input &in)
    {
        Texts texts {};
        update_steps(now_ms, in, texts);
        // the first measurement is not a step. It is the start of the position
        had_position |= in.measured;

        estimated_text.update(now_ms, in.armed, in.not_measured, in.measured, texts.estimated, texts.measured_again);
        backup_text.update(now_ms, in.armed, in.backup, !in.backup, texts.backup, texts.backup_end);

        bits = (in.not_measured ? BIT_ESTIMATED : 0) |
               (moved ? BIT_MOVED : 0) |
               (in.ekf3 ? 0 : BIT_NOT_EKF3);
        return texts;
    }

    // VX_POS
    int32_t value() const { return bits; }

private:
    // one warning at the start of a bad state, and one text at its end
    class StateText
    {
    public:
        void update(uint32_t now_ms, bool armed, bool bad, bool good, bool &start, bool &end)
        {
            if (!armed) {
                *this = {};
                return;
            }
            if (good) {
                if (!is_good) {
                    good_ms = now_ms;
                }
                is_good = true;
                was_good = true;
                if (told && now_ms - good_ms >= GOOD_TIME_MS) {
                    told = false;
                    end = true;
                }
                return;
            }
            is_good = false;
            // Only a change in this flight is news. A vehicle can fly with no
            // position from its arm on, for example in STABILIZE in a hall
            if (bad && was_good && !told && (!warned || now_ms - warned_ms >= WARNING_SPACING_MS)) {
                told = true;
                warned = true;
                warned_ms = now_ms;
                start = true;
            }
        }

    private:
        bool is_good = false;
        bool was_good = false;
        bool told = false;      // the start has its text, the end does not
        bool warned = false;
        uint32_t good_ms = 0;
        uint32_t warned_ms = 0;
    };

    void update_steps(uint32_t now_ms, const Input &in, Texts &texts)
    {
        const Vector2f step = in.step_sum - last_sum;
        const bool new_step = in.step_count != last_count;
        last_sum = in.step_sum;
        last_count = in.step_count;

        if (moved && now_ms - moved_ms >= STEP_TIME_MS) {
            moved = false;
        }
        if (!in.armed) {
            pending.zero();
            has_text_time = false;
            return;
        }
        if (new_step && had_position) {
            if (now_ms - step_ms >= STEP_TIME_MS) {
                // the older steps are small, else they have their text
                pending.zero();
            }
            step_ms = now_ms;
            pending += step;
            if (pending.length() >= STEP_LIMIT_M) {
                moved = true;
                moved_ms = now_ms;
            }
        }
        const float distance_m = pending.length();
        if (distance_m >= STEP_LIMIT_M && (!has_text_time || now_ms - text_ms >= STEP_TIME_MS)) {
            has_text_time = true;
            text_ms = now_ms;
            pending.zero();
            texts.moved_m = distance_m < UINT16_MAX - 1 ? uint16_t(lroundf(distance_m)) : UINT16_MAX;
        }
    }

    StateText estimated_text;
    StateText backup_text;

    bool had_position = false;  // there was a measured position since the boot, before the last call
    Vector2f last_sum;
    uint16_t last_count = 0;

    Vector2f pending;           // the steps that have no text
    uint32_t step_ms = 0;       // the time of the last step
    bool has_text_time = false; // text_ms is the time of a text in this flight
    uint32_t text_ms = 0;
    bool moved = false;         // BIT_MOVED
    uint32_t moved_ms = 0;

    uint8_t bits = 0;
};
