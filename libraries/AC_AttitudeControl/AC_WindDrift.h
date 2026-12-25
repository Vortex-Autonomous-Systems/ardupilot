#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: a text when the wind is too strong for the lean limit, and the
  vehicle drifts from its place. The class has no effect on the flight. See
  Copter::wind_drift_check().

  In a strong wind the position controller demands more lean than the limit
  permits. The lean limit then has its full effect, and the vehicle moves away
  with the wind. The warning comes when each of these conditions is true:

  - The controller demanded more than the lean limit for TIME_MS with no
    interruption. A usual gust is shorter: the meteorological services give a
    gust as the mean value of 3 s.
  - The full lean does not make the vehicle faster in the direction of the
    lean. An acceleration, a turn back or a brake with no wind gets the
    acceleration of the lean limit. The vehicle gets less than GAIN_PART of it
    if the wind takes the other part.
  - The vehicle does not come back: its speed in the direction of the lean is
    less than the distance below in TIME_MS. A flight at the maximum speed and
    a slow flight against the wind have more.
  - The vehicle is not at its place: the position error of the controller, or
    the way that the vehicle moved against its lean, has the distance of the
    waypoint radius. The second value is necessary, because the controller
    moves its target with the vehicle at its error limit (2 m in LOITER, and
    less in BRAKE).

  A warning ends when the lean limit had no effect for TIME_MS. Then a second
  text comes. Two warnings have SPACING_MS between them. If the drift continues,
  the warning is late, and it is not lost.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AC_WindDrift {
public:
    static constexpr uint32_t TIME_MS = 5000;
    static constexpr float GAIN_PART = 0.25f;
    static constexpr uint32_t SPACING_MS = 30000;

    // the lowest distance, for a very small waypoint radius: a usual position
    // error of a GPS
    static constexpr float DISTANCE_MIN_M = 1.0f;

    struct Input {
        uint32_t now_ms;
        bool active;                // the vehicle flies, and it controls its position
        bool limited;               // the demand is above the lean limit
        Vector2f lean_accel_ne_mss; // the demand after the lean limit
        Vector2f vel_ne_ms;
        Vector2p pos_ne_m;
        float pos_error_m;          // the horizontal error of the position controller
        float radius_m;             // the waypoint radius
    };

    enum class Text : uint8_t {
        NONE,
        DRIFT,      // the warning
        ENDED,      // the lean limit has no effect any more
    };

    // call it regularly, 10 times in each second
    Text update(const Input &in)
    {
        if (!in.active) {
            limited = false;
            warned = false;
            calm = false;
            return Text::NONE;
        }
        if (!in.limited) {
            limited = false;
            return update_end(in.now_ms);
        }
        calm = false;
        if (!limited) {
            limited = true;
            start_pos_ne_m = in.pos_ne_m;
            start_window(in);
        }
        if (!drifts(in) || warned) {
            return Text::NONE;
        }
        if (spacing && in.now_ms - warning_ms < SPACING_MS) {
            return Text::NONE;
        }
        warned = true;
        spacing = true;
        warning_ms = in.now_ms;
        return Text::DRIFT;
    }

private:
    void start_window(const Input &in)
    {
        window_ms = in.now_ms;
        window_vel_ne_ms = in.vel_ne_ms;
    }

    bool drifts(const Input &in)
    {
        const uint32_t elapsed_ms = in.now_ms - window_ms;
        const float lean_mss = in.lean_accel_ne_mss.length();
        if (elapsed_ms < TIME_MS || !is_positive(lean_mss)) {
            return false;
        }
        const Vector2f lean_dir = in.lean_accel_ne_mss / lean_mss;

        const float gain_ms = (in.vel_ne_ms - window_vel_ne_ms) * lean_dir;
        if (gain_ms >= GAIN_PART * lean_mss * elapsed_ms * 0.001f) {
            // the lean operates: look at the next time
            start_window(in);
            return false;
        }

        const float distance_m = MAX(in.radius_m, float(DISTANCE_MIN_M));
        if (in.vel_ne_ms * lean_dir >= distance_m / (TIME_MS * 0.001f)) {
            // the vehicle comes back
            return false;
        }

        const float moved_away_m = (start_pos_ne_m - in.pos_ne_m).tofloat() * lean_dir;
        return MAX(in.pos_error_m, moved_away_m) >= distance_m;
    }

    Text update_end(uint32_t now_ms)
    {
        if (!warned) {
            return Text::NONE;
        }
        if (!calm) {
            calm = true;
            calm_ms = now_ms;
        }
        if (now_ms - calm_ms < TIME_MS) {
            return Text::NONE;
        }
        warned = false;
        calm = false;
        return Text::ENDED;
    }

    bool limited = false;           // the lean limit had an effect in the last call
    Vector2p start_pos_ne_m;        // the place at the start of this effect
    uint32_t window_ms = 0;         // the start of the time in which the lean must operate
    Vector2f window_vel_ne_ms;      // the velocity at this time

    bool warned = false;            // the warning came, and it did not end
    bool calm = false;              // since calm_ms the lean limit has no effect
    uint32_t calm_ms = 0;
    bool spacing = false;           // warning_ms is valid
    uint32_t warning_ms = 0;        // the last warning
};
