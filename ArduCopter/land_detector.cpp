#include "Copter.h"

#include <AP_Stats/AP_Stats.h>              // statistics library
#include <AP_RangeFinder/AP_RangeFinder_Backend.h>

// Code to detect a crash main ArduCopter code
#define LAND_CHECK_ANGLE_ERROR_DEG  30.0f       // maximum angle error to be considered landing
#define LAND_CHECK_LARGE_ANGLE_RAD   radians(15.0f)     // maximum angle target to be considered landing
#define LAND_CHECK_ACCEL_MOVING     3.0f        // maximum acceleration after subtracting gravity


// counter of the landing signs, for land_complete_maybe. Vortex: landing_demand has the count for the landing
static uint32_t land_detector_count = 0;
// Vortex: count of loops with the ground-contact signs (see update_land_detector())
static uint32_t ground_contact_count = 0;

// Vortex: a flight mode calls this in each loop in which it goes down and can land there: a landing, the stick of
// the pilot, a velocity target. The landing then needs only the usual landing time. A mode that holds a height, or
// flies to one, does not call it. Its controller can demand a descent also in an updraft, so without the call a
// landing needs a constant height for a longer time, or a rangefinder that shows the ground (AC_LandingDemand)
void Copter::descends_to_land()
{
    landing_descent.state();
}

// Vortex: the same for a height target that can be below the ground. At this height the descent has its end.
// target_d_m: down is positive, with no offset and no terrain altitude, as the desired position of AC_PosControl
void Copter::descends_to_land(float target_d_m)
{
    landing_descent.state_target(target_d_m);
}

// run land and crash detectors
// called at MAIN_LOOP_RATE
void Copter::update_land_and_crash_detectors()
{
    // update 1hz filtered acceleration
    Vector3f accel_ef_mss = ahrs.get_accel_ef();
    accel_ef_mss.z += GRAVITY_MSS;
    land_accel_ef_filter.apply(accel_ef_mss, scheduler.get_loop_period_s());

    update_land_detector();

#if HAL_PARACHUTE_ENABLED
    // check parachute
    parachute_check();
#endif

    // Vortex F-20: end of the armed ground hold after a landing in GUIDED
    guided_ground_hold_update();

    crash_check();
    thrust_loss_check();
    yaw_imbalance_check();
}

// Vortex: returns true if the downward rangefinders show that the vehicle is on
// the ground. AC_GroundReading has the rules. Call it in each loop, also after a
// landing: the reading before the takeoff is part of the rules
bool Copter::update_ground_reading(bool landed)
{
    ground_reading.start(landed, millis());
#if AP_RANGEFINDER_ENABLED
    static_assert(RANGEFINDER_MAX_INSTANCES <= AC_GroundReading::SENSORS, "the rangefinders of the ground reading");
    // as for a healthy rangefinder in AP_SurfaceDistance
    const uint8_t valid_count_min = 3;
    for (uint8_t i = 0; i < rangefinder.num_sensors(); i++) {
        const AP_RangeFinder_Backend *sensor = rangefinder.get_backend(i);
        if (sensor == nullptr || sensor->orientation() != ROTATION_PITCH_270) {
            continue;
        }
        AC_GroundReading::Reading reading = AC_GroundReading::Reading::NONE;
        if (sensor->status() == RangeFinder::Status::OutOfRangeHigh) {
            reading = AC_GroundReading::Reading::ABOVE_RANGE;
        } else if (sensor->status() == RangeFinder::Status::Good && sensor->range_valid_count() >= valid_count_min) {
            reading = AC_GroundReading::Reading::VALID;
        }
        ground_reading.add(i, reading, sensor->distance(), sensor->ground_clearance());
    }
#endif
    return ground_reading.shows_ground();
}

// update_land_detector - checks if we have landed and updates the ap.land_complete flag
// called at MAIN_LOOP_RATE
void Copter::update_land_detector()
{
    // land detector can not use the following sensors because they are unreliable during landing
    // barometer altitude :                 ground effect can cause errors larger than 4m
    // EKF vertical velocity or altitude :  poor barometer and large acceleration from ground impact
    // earth frame angle or angle error :   landing on an uneven surface will force the airframe to match the ground angle
    // gyro output :                        on uneven surface the airframe may rock back an forth after landing
    // range finder :                       tend to be problematic at very short distances
    // input throttle :                     in slow land the input throttle may be only slightly less than hover

#if HAL_LOGGING_ENABLED
    uint16_t logging_flags = 0;
#define SET_LOG_FLAG(condition, flag) if (condition) { logging_flags |= (uint16_t)flag; }
#else
#define SET_LOG_FLAG(condition, flag)
#endif

    // Vortex: the ground-contact signs are counted only in the last branch
    bool ground_contact_signs = false;
    // Vortex: for a failsafe that waits for the end of a landing (AC_LandingFailsafe)
    bool ground_signs = false;
    bool descent_stated = false;

    const bool ground_shown = update_ground_reading(!motors->armed() || ap.land_complete);
    SET_LOG_FLAG(ground_shown, LandDetectorLoggingFlag::GROUND_READING);

    if (!motors->armed()) {
        // if disarmed, always landed.
        set_land_complete(true);
    } else if (ap.land_complete) {
#if FRAME_CONFIG == HELI_FRAME
        // if rotor speed and collective pitch are high then clear landing flag
        if (!flightmode->is_taking_off() && motors->get_takeoff_collective() && motors->get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED) {
#else
        // if throttle output is high then clear landing flag
        if (!flightmode->is_taking_off() && motors->get_throttle_out() > get_non_takeoff_throttle() && motors->get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED) {
            // this should never happen because take-off should be detected at the flight mode level
            // this here to highlight there is a bug or missing take-off detection
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
#endif
            set_land_complete(false);
        }
    } else if (standby_active) {
        // land detector will not run in standby mode
        land_detector_count = 0;
        landing_demand.reset();
    } else {

        float land_trigger_sec = LAND_DETECTOR_TRIGGER_SEC;
#if FRAME_CONFIG == HELI_FRAME
        // check for both manual collective modes and modes that use altitude hold. For manual collective (called throttle
        // because multi's use throttle), check that collective pitch is below land min collective position or throttle stick is zero.
        // Including the throttle zero check will ensure the conditions where stabilize stick zero position was not below collective min. For modes
        // that use altitude hold, check that the pilot is commanding a descent and collective is at min allowed for altitude hold modes.

        // check if landing
        const bool landing = flightmode->is_landing();
        SET_LOG_FLAG(landing, LandDetectorLoggingFlag::LANDING);
        bool motor_at_lower_limit = (flightmode->has_manual_throttle() && (motors->get_below_land_min_coll() || heli_flags.coll_stk_low) && fabsf(ahrs.get_roll_rad()) < M_PI/2.0f)
#if MODE_AUTOROTATE_ENABLED
                                    || (flightmode->mode_number() == Mode::Number::AUTOROTATE && motors->get_below_land_min_coll())
#endif
                                    || ((!get_force_flying() || landing) && motors->limit.throttle_lower && pos_control->get_vel_desired_U_ms() < 0.0f);
        bool throttle_mix_at_min = true;
#else
        // check that the average throttle output is near minimum (less than 12.5% hover throttle)
        bool motor_at_lower_limit = motors->limit.throttle_lower;
        bool throttle_mix_at_min = attitude_control->is_throttle_mix_min();
        // set throttle_mix_at_min to true because throttle is never at mix min in airmode
        // increase land_trigger_sec when using airmode
        if (flightmode->has_manual_throttle() && air_mode == AirMode::AIRMODE_ENABLED) {
            land_trigger_sec = LAND_AIRMODE_DETECTOR_TRIGGER_SEC;
            throttle_mix_at_min = true;
        }
#endif
        SET_LOG_FLAG(motor_at_lower_limit, LandDetectorLoggingFlag::MOTOR_AT_LOWER_LIMIT);
        SET_LOG_FLAG(throttle_mix_at_min, LandDetectorLoggingFlag::THROTTLE_MIX_AT_MIN);

        uint8_t land_detector_scalar = 1;
#if AP_LANDINGGEAR_ENABLED
        if (landinggear.get_wow_state() != AP_LandingGear::LG_WOW_UNKNOWN) {
            // we have a WoW sensor so lets loosen the strictness of the landing detector
            land_detector_scalar = 2;
        }
#endif

        // check for aggressive flight requests - requested roll or pitch angle below 15 degrees
        const Vector3f& angle_target_rad = attitude_control->get_att_target_euler_rad();
        bool large_angle_request = angle_target_rad.xy().length_squared() > sq(LAND_CHECK_LARGE_ANGLE_RAD);
        SET_LOG_FLAG(large_angle_request, LandDetectorLoggingFlag::LARGE_ANGLE_REQUEST);

        // check for large external disturbance - angle error over 30 degrees
        const float angle_error = attitude_control->get_att_error_angle_deg();
        bool large_angle_error = (angle_error > LAND_CHECK_ANGLE_ERROR_DEG);
        SET_LOG_FLAG(large_angle_error, LandDetectorLoggingFlag::LARGE_ANGLE_ERROR);

        // check that the airframe is not accelerating (not falling or braking after fast forward flight)
        bool accel_stationary = (land_accel_ef_filter.get().length() <= LAND_DETECTOR_ACCEL_MAX * land_detector_scalar);
        SET_LOG_FLAG(accel_stationary, LandDetectorLoggingFlag::ACCEL_STATIONARY);

        // check that vertical speed is within 1m/s of zero
        float vel_d_ms = 0;
        UNUSED_RESULT(AP::ahrs().get_velocity_D(vel_d_ms, copter.vibration_check.high_vibes));
        const bool descent_rate_low = fabsf(vel_d_ms) < LAND_DETECTOR_VEL_Z_MAX * land_detector_scalar;
        SET_LOG_FLAG(descent_rate_low, LandDetectorLoggingFlag::DESCENT_RATE_LOW);

        // if we have a healthy rangefinder only allow landing detection below 2 meters
        bool rangefinder_check = (!rangefinder_alt_ok() || rangefinder_state.alt_m_filt.get() < LAND_RANGEFINDER_MIN_ALT_M);
        SET_LOG_FLAG(rangefinder_check, LandDetectorLoggingFlag::RANGEFINDER_BELOW_2M);

        // if we have weight on wheels (WoW) or ambiguous unknown. never no WoW
#if AP_LANDINGGEAR_ENABLED
        const bool WoW_check = (landinggear.get_wow_state() == AP_LandingGear::LG_WOW || landinggear.get_wow_state() == AP_LandingGear::LG_WOW_UNKNOWN);
#else
        const bool WoW_check = true;
#endif
        SET_LOG_FLAG(WoW_check, LandDetectorLoggingFlag::WOW);

        // Vortex F-16, F-20: the signs of ground contact that do not use the
        // lean demand. The vehicle can touch down with a lean demand over 15
        // degrees, for example after a fast descent while it moves. On the
        // ground the vehicle cannot move: the position or velocity error
        // stays and the velocity I term winds up, until the demand is at the
        // lean limit of the position controller (ATC_ANGLE_MAX, 30 degrees by
        // default; LOIT_ANG_MAX limits only the pilot acceleration).
        // large_angle_request (and large_angle_error) then stay true and
        // throttle_mix_at_min false. The upstream soften needs
        // land_complete_maybe, which needs these same checks, so the vehicle
        // stays armed on the ground (a deadlock). The crash check does not
        // help: it needs an actual lean over 15 degrees (crash_check.cpp
        // CRASH_CHECK_ANGLE_MIN_DEG), and the vehicle is level on the ground.
        //
        // When the signs stay true for LAND_DETECTOR_MAYBE_TRIGGER_SEC,
        // ground_contact_maybe is true. The position controller then relaxes
        // its horizontal demand in each mode
        // (AC_PosControl::NE_set_ground_contact()), and update_throttle_mix()
        // selects the minimum mix. So the full checks below can detect the
        // landing.
        //
        // The signs can also be true in the air: in a strong updraft a
        // vehicle that holds its altitude can have the motors at the lower
        // limit with no acceleration and no vertical speed. So a contact can
        // start only while a real descent is demanded. The sign of the
        // desired speed is not sufficient: after a descent the speed decays
        // to zero and keeps its sign for many seconds. A mode that lands can
        // also hold its altitude, so is_landing() is not sufficient.
        //
        // The demand can end on the ground, for example when a position
        // target below the ground is reached by the shaped path. A contact
        // that started continues then for 3 s, so that the checks have the
        // time to detect the landing. The time is short, because the vehicle
        // can also be in the air. AC_LandingDemand has these rules.
        //
        // The desired speed is valid only while the vertical controller
        // runs, and the relax acts only in the horizontal controller.
        //
        // The landing needs the demand too. The signs with the minimum mix can
        // also stay true in the updraft: the maximum mix has the ratio of the
        // vertical controller as its value, and this ratio decreases while the
        // motors are at the lower limit. So land_detector_count, which has no
        // demand, gives only land_complete_maybe. AC_LandingDemand has its own
        // count for the landing. The demand counts only if the flight mode
        // states that it goes down to land, see descends_to_land(). With no
        // demand a landing needs 10 s with the
        // signs and a constant height. If the downward rangefinders show the
        // ground, it needs only the usual landing time. These two landings
        // accept short absences of the lower limit of the motors. There is no
        // exception for a mode that lands, because such a mode can hold its
        // altitude.
        //
        // In a mode with no vertical controller the signs are sufficient.
        //
        // A landing on a target that moves climbs or holds its height with no
        // target (AC_PrecLand_Lost). Then there are no signs. Each of these
        // steps has a time limit.
        AC_LandingSigns signs {};
#if AC_PRECLAND_ENABLED
        signs.stays_up = flightmode->is_landing() && precland_lost.stays_up();
#endif
#if MODE_AUTO_ENABLED
        // a payload place holds its altitude on the ground while it releases
        // its load. A landing there stops the mission after a good release
        // With a failsafe that waits there is no good release: the landing is the end
        signs.releases_load = mode_auto.in_payload_release() && !landing_failsafe.waits();
#endif
        signs.accel_low = accel_stationary;
        signs.speed_low = descent_rate_low;
        signs.rangefinder_low = rangefinder_check;
        signs.weight_on_wheels = WoW_check;
        signs.motors_low = motor_at_lower_limit;
        signs.mix_at_min = throttle_mix_at_min;
        signs.large_angle_request = large_angle_request;
        signs.large_angle_error = large_angle_error;

        AC_LandingDemand::Input demand {};
        demand.now_ms = millis();
        demand.count_limit = uint32_t(land_trigger_sec*scheduler.get_loop_rate_hz());
        demand.landing_ms = uint32_t(land_trigger_sec*1000.0f);
#if FRAME_CONFIG != HELI_FRAME
        // a helicopter has the demand in motor_at_lower_limit
        demand.controller_active = pos_control->D_is_active();
#endif
        demand.vel_desired_ms = pos_control->get_vel_desired_U_ms();
        demand.height_m = pos_control->get_pos_estimate_U_m();
        landing_descent.fill(demand, pos_control->get_pos_offset_U_m(), pos_control->get_pos_terrain_D_m());
        signs.fill(demand);
        demand.ground_shown = ground_shown;
        const bool landed = landing_demand.update(demand);
        SET_LOG_FLAG(landing_demand.landing_permitted(), LandDetectorLoggingFlag::LANDING_PERMITTED);
        SET_LOG_FLAG(landing_demand.slow_runs(), LandDetectorLoggingFlag::SLOW_LANDING);

        ground_contact_signs = signs.contact(pos_control->NE_is_active(), pos_control->D_is_active(),
                                             landing_demand.contact_permitted(ground_contact_maybe));

#if FRAME_CONFIG != HELI_FRAME
        ground_signs = signs.other() && signs.motors_low && pos_control->D_is_active();
        descent_stated = landing_demand.landing_permitted();
#endif

        if (signs.landing()) {
            // landed criteria met - increment the counter for land_complete_maybe
            if (land_detector_count < land_trigger_sec*scheduler.get_loop_rate_hz()) {
                land_detector_count++;
            }
        } else {
            // we've sensed movement up or down so reset land_detector
            land_detector_count = 0;
        }
        if (landed) {
            // Vortex F-20: before set_land_complete(), which can disarm
            guided_ground_hold_start();
            set_land_complete(true);
        }
    }

    // Vortex: the flight mode states it again in the next loop
    landing_descent.clear();

    set_land_complete_maybe(ap.land_complete || (land_detector_count >= LAND_DETECTOR_MAYBE_TRIGGER_SEC*scheduler.get_loop_rate_hz()));

    // Vortex: ground contact, see the comment above ground_contact_signs
    if (ground_contact_signs) {
        if (ground_contact_count < LAND_DETECTOR_MAYBE_TRIGGER_SEC*scheduler.get_loop_rate_hz()) {
            ground_contact_count++;
        }
    } else {
        ground_contact_count = 0;
    }
    ground_contact_maybe = !ap.land_complete && (ground_contact_count >= LAND_DETECTOR_MAYBE_TRIGGER_SEC*scheduler.get_loop_rate_hz());

    // Vortex F-20: the one place that relaxes the horizontal controller, for
    // each mode. The deck of a ship moves: the vehicle must not brake against
    // it. In the last part of a landing on a target that moves, the ground has
    // the velocity of the target. In all other cases it is the earth
    Vector2f ground_vel_ne_ms;
#if AC_PRECLAND_ENABLED
    if (flightmode->is_landing() && precland_lost.in_last_part()) {
        ground_vel_ne_ms = precland_limit.target_velocity();
    }
#endif
    // A payload place that stands on the ground demands no descent while it waits, and its climb must start
    // level. It keeps the result of its touchdown (AP_Gripper_PlaceGround)
#if MODE_AUTO_ENABLED
    const bool place_stands = !ap.land_complete && mode_auto.payload_place_stands();
#else
    const bool place_stands = false;
#endif
    SET_LOG_FLAG(place_stands, LandDetectorLoggingFlag::PLACE_STANDS);

    // Vortex: a failsafe finishes a landing. A place that stands had its touchdown in a descent to land. The relax of the
    // horizontal demand continues in the wait
    landing_failsafe_update(ground_signs, ap.land_complete_maybe || ground_contact_maybe || place_stands,
                            descent_stated || place_stands);
    pos_control->NE_set_ground_contact(ground_contact_maybe || place_stands || landing_failsafe.waits(), ground_vel_ne_ms);

#if HAL_LOGGING_ENABLED
// @LoggerMessage: LDET
// @Description: Land Detector State
// @Field: TimeUS: Time since system startup
// @Field: Flags: boolean state flags
// @FieldBitmaskEnum: Flags: Copter::LandDetectorLoggingFlag
// @Field: Count: landing_detector pass count
// @Field: HChg: change of height since the start of the landing time, up is positive
    SET_LOG_FLAG(ap.land_complete, LandDetectorLoggingFlag::LANDED);
    SET_LOG_FLAG(ap.land_complete_maybe, LandDetectorLoggingFlag::LANDED_MAYBE);
    SET_LOG_FLAG(standby_active, LandDetectorLoggingFlag::STANDBY_ACTIVE);
    SET_LOG_FLAG(ground_contact_maybe, LandDetectorLoggingFlag::GROUND_CONTACT_MAYBE);
    Log_LDET(logging_flags, land_detector_count, landing_demand.get_height_change_m());
#undef SET_LOG_FLAG
#endif
}

#if HAL_LOGGING_ENABLED
void Copter::Log_LDET(uint16_t logging_flags, uint32_t detector_count, float height_change_m)
{
    // do not log if no change:
    if (logging_flags == land_detector.last_logged_flags &&
        detector_count == land_detector.last_logged_count) {
        return;
    }
    // do not log more than 50Hz:
    const auto now = AP_HAL::millis();
    if (now - land_detector.last_logged_ms < 20) {
        return;
    }

    land_detector.last_logged_count = detector_count;
    land_detector.last_logged_flags = logging_flags;
    land_detector.last_logged_ms = now;

    AP::logger().WriteStreaming(
        "LDET",
        "TimeUS," "Flags," "Count," "HChg",
        "s"       "-"      "-"      "m",
        "F"       "-"      "-"      "0",
        "Q"       "H"      "I"      "f",
        AP_HAL::micros64(),
        logging_flags,
        land_detector_count,
        height_change_m
    );
}
#endif

// set land_complete flag and disarm motors if disarm-on-land is configured
void Copter::set_land_complete(bool b)
{
    // if no change, exit immediately
    if( ap.land_complete == b )
        return;

    land_detector_count = 0;
    landing_demand.reset();

#if HAL_LOGGING_ENABLED
    if(b){
        AP::logger().Write_Event(LogEvent::LAND_COMPLETE);
    } else {
        AP::logger().Write_Event(LogEvent::NOT_LANDED);
    }
#endif
    ap.land_complete = b;

#if AP_STATS_ENABLED
    AP::stats()->set_flying(!b);
#endif

    // tell AHRS flying state
    set_likely_flying(!b);

    if (!b) {
        // not landed, no further action
        return;
    }

    // Vortex F-20: the armed ground hold after a landing in GUIDED disarms
    // the vehicle after its time, so disarm-on-land does not
    if (guided_ground_hold.active) {
        return;
    }

    // landed; trigger disarm-on-land if configured
    if ((g.throttle_behavior & THR_BEHAVE_DISARM_ON_LAND_DETECT) == 0) {
        // not configured to disarm on landing detection
        return;
    }

    if (!motors->armed()) {
        // we are not currently armed, so we don't need to disarm:
        // n.b. should this be checking vehicle-armed rather than motors-armed?
        return;
    }

    if (flightmode->has_manual_throttle()) {
        // we do not use the landing detector to disarm if the vehicle
        // is in e.g. STABILIZE.  The normal DISARM_DELAY logic applies.
        return;
    }

    // the flightmode may not allow disarm on landing.  Note that this
    // check returns false for the LAND flight mode - it checks the
    // landing detector (ap.land_complete) itself.
    if (!flightmode->allows_arming(AP_Arming::Method::LANDING)) {
        return;
    }

    // all checks passed, disarm the vehicle:
    arming.disarm(AP_Arming::Method::LANDED);
}

// set land complete maybe flag
void Copter::set_land_complete_maybe(bool b)
{
    // if no change, exit immediately
    if (ap.land_complete_maybe == b)
        return;

    if (b) {
        LOGGER_WRITE_EVENT(LogEvent::LAND_COMPLETE_MAYBE);
    }
    ap.land_complete_maybe = b;
}

// sets motors throttle_low_comp value depending upon vehicle state
//  low values favour pilot/autopilot throttle over attitude control, high values favour attitude control over throttle
//  has no effect when throttle is above hover throttle
void Copter::update_throttle_mix()
{
#if FRAME_CONFIG != HELI_FRAME
    // if disarmed or landed prioritise throttle
    if (!motors->armed() || ap.land_complete) {
        attitude_control->set_throttle_mix_min();
        return;
    }

    if (flightmode->has_manual_throttle()) {
        // manual throttle
        if (channel_throttle->get_control_in() <= 0 && air_mode != AirMode::AIRMODE_ENABLED) {
            attitude_control->set_throttle_mix_min();
        } else {
            attitude_control->set_throttle_mix_man();
        }
    } else {
        // autopilot controlled throttle

        // check for aggressive flight requests - requested roll or pitch angle below 15 degrees
        const Vector3f& angle_target_rad = attitude_control->get_att_target_euler_rad();
        bool large_angle_request = angle_target_rad.xy().length_squared() > sq(LAND_CHECK_LARGE_ANGLE_RAD);

        // check for large external disturbance - angle error over 30 degrees
        const float angle_error = attitude_control->get_att_error_angle_deg();
        bool large_angle_error = (angle_error > LAND_CHECK_ANGLE_ERROR_DEG);

        // check for large acceleration - falling or high turbulence
        const bool accel_moving = (land_accel_ef_filter.get().length() > LAND_CHECK_ACCEL_MOVING);

        // check for requested descent
        bool descent_not_demanded = pos_control->get_vel_desired_U_ms() >= 0.0f;

        // check if landing
        const bool landing = flightmode->is_landing();

        // Vortex F-20: on suspected ground contact, a lean demand and the end
        // of the descent demand do not select the maximum mix. The land
        // detector needs the minimum mix, and the motors are at the lower
        // limit. The other conditions stay.
        // A payload place that releases its load is different: it holds its
        // altitude on the ground and then climbs. A landing there stops the
        // mission after a good release
        if (ground_contact_maybe) {
            large_angle_request = false;
#if MODE_AUTO_ENABLED
            if (!mode_auto.in_payload_release()) {
                descent_not_demanded = false;
            }
#else
            descent_not_demanded = false;
#endif
        }

        if (((large_angle_request || get_force_flying()) && !landing) || large_angle_error || accel_moving || descent_not_demanded) {
            attitude_control->set_throttle_mix_max(pos_control->get_vel_D_control_ratio());
        } else {
            attitude_control->set_throttle_mix_min();
        }
    }
#endif
}

// helper function for force flying flag
bool Copter::get_force_flying() const
{
#if FRAME_CONFIG == HELI_FRAME
    if (attitude_control->get_inverted_flight()) {
        return true;
    }
#endif
    return force_flying;
}
