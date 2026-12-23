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

    // the check for the ground after a failed release: how long (ms), and
    // the highest descent speed (m/s). In the air the vehicle descends at
    // most 1.5 m
    static constexpr uint32_t GROUND_CHECK_MS = 3000;
    static constexpr float GROUND_CHECK_SPEED_MAX_MS = 0.5f;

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

      The release holds the altitude, and in a payload place the land
      detector does not complete a landing in that hold
      (Copter::update_throttle_mix()): a good release continues with the
      climb. So a failed release does not know if it landed. After a
      touchdown the vehicle first descends slowly for GROUND_CHECK_MS. On
      the ground the thrust then goes to its lower limit and the land
      detector decides. A vehicle that possibly landed does not climb.
     */
    static Failure failed_release(bool landed, bool maybe_landed, bool touchdown, uint32_t failed_ms, uint32_t now_ms)
    {
        if (landed) {
            return Failure::STAY_ON_GROUND;
        }
        if (maybe_landed || (touchdown && now_ms - failed_ms < GROUND_CHECK_MS)) {
            return Failure::CHECK_GROUND;
        }
        return Failure::CLIMB;
    }
};
