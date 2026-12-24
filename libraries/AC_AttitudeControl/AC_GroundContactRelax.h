#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex F-20: the scale and the damping of the ground-contact relax. See
  AC_PosControl::NE_apply_ground_contact(). The class uses only its
  arguments (also for the time), so that a unit test can prove it.
 */
class AC_GroundContactRelax {
public:
    // time constant (s)
    static constexpr float TC = 0.5f;

    // maximum of the velocity damping that stays in the relax (m/s/s). It is
    // a lean of 10 degrees, which is less than the 15 degrees that block the
    // land detector
    static constexpr float DAMP_MAX_MSS = 1.7f;

    // the part of a first-order filter for one step of dt_s
    static float alpha(float dt_s)
    {
        return is_positive(dt_s) ? dt_s / (dt_s + TC) : 0.0f;
    }

    // no relax
    void reset() { scale = 1.0f; }

    // the scale moves to 0 while the contact is true, and back to 1
    void update(bool contact, float dt_s)
    {
        if (contact) {
            scale -= scale * alpha(dt_s);
        } else if (scale < 1.0f) {
            scale += (1.0f - scale) * alpha(dt_s);
            if (scale > 0.99f) {
                scale = 1.0f;
            }
        }
    }

    // false: the demand of the upstream controller does not change
    bool active() const { return scale < 1.0f; }

    // 1 is no relax, 0 is a full relax
    float get_scale() const { return scale; }

    // The velocity for the damping: relative to the ground below the vehicle,
    // for example a deck that moves. A velocity of the ground of 0, or one that
    // is not finite, gives the velocity of the vehicle with no change
    static Vector2f relative_velocity(const Vector2f &vel_ms, const Vector2f &ground_vel_ms)
    {
        if (ground_vel_ms.is_nan() || ground_vel_ms.is_inf()) {
            return vel_ms;
        }
        return vel_ms - ground_vel_ms;
    }

    // the relaxed acceleration demand (m/s/s) from the demand of the
    // controller, relative_velocity() (m/s) and the P gain of the velocity
    // controller. The damping replaces the part that the scale removes
    Vector2f demand(const Vector2f &accel_mss, const Vector2f &vel_ms, float vel_p) const
    {
        if (!active()) {
            return accel_mss;
        }
        Vector2f damping_mss = vel_ms * (-vel_p);
        damping_mss.limit_length(DAMP_MAX_MSS);
        return accel_mss * scale + damping_mss * (1.0f - scale);
    }

private:
    float scale = 1.0f;
};
