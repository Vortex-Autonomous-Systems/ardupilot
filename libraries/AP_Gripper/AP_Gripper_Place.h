#pragma once

#include <stdint.h>

/*
  Vortex: the decisions of a payload place (Copter PayloadPlace) about a
  release that a payload board must confirm. The functions use only their
  arguments (also for the time), so that a unit test can prove them.
 */
class AP_Gripper_Place {
public:
    // how long the board has to confirm the release (ms)
    static constexpr uint32_t CONFIRM_TIMEOUT_MS = 5000;

    // how long the place must feel the ground before it releases (ms)
    static constexpr uint32_t PLACED_CHECK_MS = 500;

    // the check for the ground after a failed release: how long (ms), and
    // the highest descent speed (m/s). In the air the vehicle descends at
    // most 1.5 m
    static constexpr uint32_t GROUND_CHECK_MS = 3000;
    static constexpr float GROUND_CHECK_SPEED_MAX_MS = 0.5f;

    // A low descent speed needs more time: the check ends only after a
    // demanded descent of this distance (m). The noise of the height
    // estimate is some cm, and half of the distance must be larger
    static constexpr float GROUND_CHECK_DISTANCE_M = 1.0f;
    // The part of the demanded descent that shows a vehicle in the air. The
    // controller moves the height estimate with the demand, less the start of
    // the descent: a model gives 0.8 or more of it. On the ground it is 0 and
    // the error of the estimate. The limit is between the two
    static constexpr float GROUND_CHECK_PART = 0.5f;

    enum class Wait : uint8_t {
        CONTINUE,
        RELEASED,
        FAILED,
    };

    // the wait for the confirmation of the release
    static Wait wait_for_release(bool released, uint32_t start_ms, uint32_t now_ms)
    {
        if (released) {
            return Wait::RELEASED;
        }
        return now_ms - start_ms >= CONFIRM_TIMEOUT_MS ? Wait::FAILED : Wait::CONTINUE;
    }

    /*
      PLDP_DELAY: the wait on the ground after a good release. It starts when
      the release is complete: a payload board can need some seconds to
      confirm it. It is never shorter than the time from the touchdown.

      placed_ms: the place felt the ground since this time. released_ms: the
      release was complete. With no gripper these are the same touchdown.
     */
    static bool climb_waits(uint32_t now_ms, uint32_t placed_ms, uint32_t released_ms, float delay_s)
    {
        const uint32_t delay_ms = delay_s > 0.0f ? uint32_t(delay_s * 1000.0f) : 0;
        return now_ms - released_ms < delay_ms || now_ms - placed_ms < PLACED_CHECK_MS + delay_ms;
    }

    /*
      The height in the check for the ground. A vehicle in the air follows the
      demanded descent, a vehicle on the ground cannot. If the vehicle does not
      follow it, the check starts again: the vehicle is on the ground, or a
      strong updraft holds it. A height that is not a number does not follow.
     */
    class DescentCheck {
    public:
        void start(uint32_t now_ms, float height_m)
        {
            start_ms = now_ms;
            start_height_m = height_m;
        }

        // Call it in each loop of the check. speed_ms: the demanded descent
        // speed, down is positive. height_m: up is positive. Returns true in
        // the loop in which the check shows a vehicle in the air
        bool in_the_air(uint32_t now_ms, float height_m, float speed_ms)
        {
            const uint32_t time_ms = now_ms - start_ms;
            const float demanded_m = speed_ms * float(time_ms) * 0.001f;
            if (time_ms < GROUND_CHECK_MS || demanded_m < GROUND_CHECK_DISTANCE_M) {
                return false;
            }
            const bool follows = start_height_m - height_m > demanded_m * GROUND_CHECK_PART;
            start(now_ms, height_m);
            return follows;
        }

    private:
        uint32_t start_ms = 0;
        float start_height_m = 0.0f;
    };

    enum class Failure : uint8_t {
        STAY_ON_GROUND,     // ground idle, no take-off
        CHECK_GROUND,       // descend slowly until the land detector decides
        CLIMB,              // climb to the start altitude and hold
    };

    /*
      What a vehicle does after a failed release. A person can be near a
      vehicle that landed, so it does not take off again.

      - landed: the land detector detected a landing.
      - maybe_landed: the land detector has the first signs of a landing.
        They end after about one second: with a landing, or in the air.
      - touchdown: the place started the release because it felt the ground
        (less thrust, or the land detector), or because the pilot opened
        the gripper in the descent. The vehicle can be on the ground in the
        two cases.
      - in_the_air: DescentCheck shows that the vehicle follows the descent.

      The release holds the altitude, and in a payload place the land
      detector does not complete a landing in that hold
      (Copter::update_throttle_mix()): a good release continues with the
      climb. So a failed release does not know if it landed. After a
      touchdown the vehicle first descends slowly. On the ground the thrust
      then goes to its lower limit and the land detector decides. The time of
      this depends on the tune of the vehicle, so the time alone never gives
      a climb: the height must show that the vehicle is in the air. A vehicle
      that possibly landed does not climb.
     */
    static Failure failed_release(bool landed, bool maybe_landed, bool touchdown, bool in_the_air)
    {
        if (landed) {
            return Failure::STAY_ON_GROUND;
        }
        if (maybe_landed || (touchdown && !in_the_air)) {
            return Failure::CHECK_GROUND;
        }
        return Failure::CLIMB;
    }

    /*
      The climb after a failed release. The load can hang on something at the
      ground, and the vehicle then pulls on it with all its thrust.

      The climb makes progress if the vehicle comes PROGRESS_M higher than
      before in NO_PROGRESS_MS. The slowest climb speed of the parameters is
      0.1 m/s, and it gives 6 m in this time. With no progress the vehicle
      stops the climb and holds. The end of the desired path is not
      sufficient for a climb that is complete, because the path can come to
      its end while the vehicle hangs below it.

      The hold is SLACK_M lower than the present height. At the present height
      the height error is zero, so the thrust would not decrease and the line
      would stay tight. The vehicle does not go down more: a load can be below
      it.
     */
    class FailedClimb {
    public:
        static constexpr float PROGRESS_M = 0.5f;
        static constexpr uint32_t NO_PROGRESS_MS = 60000;
        static constexpr float ARRIVED_M = 0.5f;
        static constexpr float SLACK_M = 0.3f;

        enum class Step : uint8_t {
            CLIMB,
            ARRIVED,        // the vehicle is at the start height
            NO_PROGRESS,
        };

        void start(float height_m, uint32_t now_ms)
        {
            highest_m = height_m;
            progress_ms = now_ms;
        }

        // path_ended: the desired height is the start height
        Step update(bool path_ended, float height_m, float start_height_m, uint32_t now_ms)
        {
            if (path_ended && height_m >= start_height_m - ARRIVED_M) {
                return Step::ARRIVED;
            }
            if (height_m >= highest_m + PROGRESS_M) {
                start(height_m, now_ms);
            }
            return now_ms - progress_ms >= NO_PROGRESS_MS ? Step::NO_PROGRESS : Step::CLIMB;
        }

        // the height of the hold after the climb. It is never above the vehicle, so the hold does not pull
        static float hold_height_m(Step step, float height_m, float start_height_m)
        {
            const float hold_m = step == Step::NO_PROGRESS ? height_m - SLACK_M : height_m;
            return hold_m < start_height_m ? hold_m : start_height_m;
        }

    private:
        float highest_m = 0;        // the height at the last progress
        uint32_t progress_ms = 0;
    };

    /*
      The place item that already delivered its load. A place item that
      starts with an open gripper has no load that it can release, and it
      gives a text. One item is different: a mode change can stop an item
      after its release, and the mission then starts the same item again.
      That item delivered its load.

      A gripper can have no sensor: "released" is then the state after an
      own release command, and not a measurement. A gripper that got no
      command since the boot is not "released", and the place releases it.
     */
    class Delivery {
    public:
        // the place item: its number, the time of the arm, and the time of the last change of the mission
        struct Item {
            uint16_t index;
            uint32_t arm_ms;
            uint32_t mission_ms;
        };

        // a place item starts, also a second time after a mode change
        void start(const Item &item, bool gripper_released)
        {
            present = item;
            if (!gripper_released) {
                // a closed gripper can have a new load
                sent = false;
            }
        }

        // the present item sends its release to the gripper
        void release()
        {
            sent = true;
            last = present;
        }

        // the item came to its end. A later start of the same item is a new delivery
        void complete() { sent = false; }

        // the present item finds an open gripper before its descent. Returns true if this item did not release a load
        bool not_released() const
        {
            return !(sent && last.index == present.index && last.arm_ms == present.arm_ms && last.mission_ms == present.mission_ms);
        }

    private:
        bool sent = false;
        Item last {};       // the item that sent the release
        Item present {};
    };
};
