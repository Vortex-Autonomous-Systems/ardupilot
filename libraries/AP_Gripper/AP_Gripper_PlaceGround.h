#pragma once

#include <stdint.h>

/*
  Vortex: does a vehicle in a payload place (Copter PayloadPlace) stand on the
  ground while it releases its load and waits?

  A vehicle on the ground cannot move. If the position estimate moves (the
  drift of the GPS), a position error stays, and the horizontal controller
  collects a lean demand. The climb after the release must start level. So
  the vehicle removes the horizontal demand while it stands
  (AC_PosControl::NE_set_ground_contact()).

  A vehicle in the air must hold its position. So stands() needs a touchdown
  that the land detector saw: its first signs, with the motors at the lower
  limit while a descent is demanded. The thrust alone is not sufficient: it
  also decreases when a load on a line comes to the ground and the vehicle is
  in the air.

  The place can feel the ground with the thrust before the land detector has
  its signs. A model of the vertical controller with its default gains gives
  0.5 s for the thrust, and for the signs 0.4 s with 1 m/s, 0.8 s with 0.5 m/s
  and 1.8 s with 0.2 m/s. So the place demands its descent for a short time
  more (looks()), while the gripper opens. On the ground the signs come. In
  the air the vehicle goes down, and this ends the search.

  The class uses only its arguments (also for the time), so that a unit test
  can prove it.
 */
class AP_Gripper_PlaceGround {
public:
    // the maximum time of the search. The model gives 2.8 s after the thrust
    // for a quarter of the default I gain and 0.2 m/s
    static constexpr uint32_t LOOK_MS = 3000;

    // a vehicle that goes down by more than this in the search is in the air
    // (m). The noise of the height estimate is some cm
    static constexpr float LOOK_DROP_M = 0.2f;

    // a vehicle with a larger horizontal speed does not stand (m/s). The drift
    // of a GPS is slower. In the air this limits the movement if the signs of
    // the land detector were wrong, for example in a strong updraft
    static constexpr float MOVE_SPEED_MS = 0.5f;

    // The vehicle that stands holds a height this much below its place (m). An
    // error of the height estimate then does not increase the thrust in a long
    // wait. If the vehicle is in the air, it goes down this distance only
    static constexpr float STAND_BELOW_M = 0.3f;

    struct Input {
        uint32_t now_ms;
        float height_m;         // the height of the vehicle, up is positive
        float speed_ne_ms;      // the horizontal speed
        bool ground_signs;      // the land detector has the first signs of a landing
        bool takeoff_thrust;    // the thrust can lift the vehicle
    };

    // the release starts
    void start(uint32_t now_ms, float height_m)
    {
        state = State::LOOKS;
        start_ms = now_ms;
        start_height_m = height_m;
    }

    // the release and its wait ended
    void stop() { state = State::NOT_KNOWN; }

    // call it in each loop after start()
    void update(const Input &in)
    {
        switch (state) {
        case State::NOT_KNOWN:
            break;
        case State::LOOKS:
            if (in.ground_signs) {
                state = State::STANDS;
            } else if (start_height_m - in.height_m > LOOK_DROP_M || in.now_ms - start_ms >= LOOK_MS) {
                state = State::NOT_KNOWN;
            }
            break;
        case State::STANDS:
            if (in.takeoff_thrust || in.speed_ne_ms > MOVE_SPEED_MS) {
                state = State::NOT_KNOWN;
            }
            break;
        }
    }

    // true: demand a descent, so that the land detector can see the ground
    bool looks() const { return state == State::LOOKS; }

    // true: the vehicle stands on the ground
    bool stands() const { return state == State::STANDS; }

private:
    enum class State : uint8_t {
        NOT_KNOWN,      // in the air, or not sure: the vehicle holds its position
        LOOKS,
        STANDS,
    };
    State state = State::NOT_KNOWN;
    uint32_t start_ms = 0;
    float start_height_m = 0.0f;
};
