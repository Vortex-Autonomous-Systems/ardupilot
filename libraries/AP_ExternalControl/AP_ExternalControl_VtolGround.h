#pragma once

/*
  Vortex F-19 (S-125, EC-02): a QuadPlane that is armed in GUIDED on the
  ground waits for the take-off command, and its lift motors idle.
  QuadPlane::is_flying_vtol() uses this rule. Without it, the upstream
  landing detector reports "flying" 5 s after the motors start to idle, and
  the vehicle refuses the take-off and the normal disarm.
  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_ExternalControl_VtolGround
{
public:
    // the largest throttle demand of a lift motor that gives no lift. It is
    // the limit of QuadPlane::is_flying_vtol()
    static constexpr float IDLE_THROTTLE_LIMIT = 0.01f;

    /*
      true when the lift motors do not carry the vehicle in GUIDED:
      - guided: the mode is GUIDED
      - takeoff: a take-off command runs
      - ground_idle: the spool state of the motors is GROUND_IDLE
      - throttle: the throttle demand of the motors, 0 to 1
      It says nothing about flight on the wing: Plane::is_flying() examines
      the ground speed and the airspeed for that.
     */
    static constexpr bool idle_in_guided(bool guided, bool takeoff, bool ground_idle, float throttle)
    {
        return guided && !takeoff && ground_idle && throttle <= IDLE_THROTTLE_LIMIT;
    }

    /*
      true when a QuadPlane waits on the ground in its mission:
      - vtol_mode: the lift motors carry the vehicle, not the wing
      - shut_down, ground_idle: the spool state of the motors. In the air these
        two states come only for the short time in which the motors start after a
        flight on the wing
      The landing detector does not give this state: it says "flying" 5 s after
      the motors start to idle.
     */
    static constexpr bool waits_in_mission(bool vtol_mode, bool shut_down, bool ground_idle)
    {
        return vtol_mode && (shut_down || ground_idle);
    }

    /*
      true when the mission can lift the aircraft from the ground after a
      companion segment:
      - quadplane: the lift motors are available. Each item can start them
      - throttle_suppressed: the forward motor stays off until a take-off, or until
        the aircraft moves
      - takeoff_follows: a take-off or a script is in the items that follow
     */
    static constexpr bool segment_end_can_lift(bool quadplane, bool throttle_suppressed, bool takeoff_follows)
    {
        return quadplane || !throttle_suppressed || takeoff_follows;
    }
};
