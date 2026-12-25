#pragma once

#include <AP_Math/AP_Math.h>
#include <AP_Proximity/AP_Proximity_MAV_Setup.h>

/*
  Vortex: the data for the Return around obstacles (Copter, RTL_OBS_ENABLE 1).

  Owner ruling of 2026-12-24: the companion finds the obstacles and proposes a
  way around them. The autopilot decides at each step (AC_Avoid_Return.h).

  AP_Proximity shows a direction with no data as a direction with no obstacle.
  For the Return, "not known" and "free" are different. Thus this class keeps
  the distances of the last OBSTACLE_DISTANCE message.

  "Free" means: no obstacle in the reliable range, range_m(). The speed of the
  Return permits a stop in this range, and each message is a new check. Thus no
  flight depends on data from a larger distance. An obstacle that is farther
  away than PRXn_MAX, but in the range of the message, blocks the way.

  The classes use only their arguments, so that a unit test can prove them.
 */
class AC_Avoid_ReturnView
{
public:
    static constexpr uint8_t NUM = 72;                  // the distances of one message
    static constexpr uint16_t NOT_KNOWN_CM = 65535;     // the value of the message for "not known"
    static constexpr uint32_t OLD_MS = 500;             // as AP_Proximity_MAV

    enum class Way : uint8_t {
        NOT_KNOWN,
        FREE,
        BLOCKED,
    };

    // Take one message. width_deg is the angle of one distance. The angle of the
    // first distance from the nose is message_offset_deg and PRXn_YAW_CORR. If
    // the sensor is upside down, the angles go counterclockwise.
    // AP_Proximity_MAV has the same rule. yaw_deg and position are the heading
    // and the position (north and east in m) of the vehicle now. reset_ms is
    // the time of the last jump of the position estimate
    void set(uint32_t now_ms, const uint16_t *distances, float width_deg, float message_offset_deg,
             const AP_Proximity_MAV_Setup &setup,
             uint16_t min_distance_cm, uint16_t max_distance_cm, float yaw_deg, const Vector2f &position,
             uint32_t reset_ms)
    {
        // the check for a number that is not finite is before each comparison
        if (!isfinite(width_deg) || width_deg < 1.0f || width_deg > 45.0f) {
            return;
        }
        const float offset_deg = message_offset_deg + setup.yaw_correction_deg;
        if (!isfinite(offset_deg)) {
            // as no message: the direction of the distances is not known
            return;
        }
        sign = setup.upside_down ? -1.0f : 1.0f;
        const uint8_t new_num = uint8_t(MIN((360.0f / width_deg) + 0.5f, float(NUM)));
        bool same = count > 0 && new_num == num;
        bool obstacle = false;
        bool has_data = false;
        for (uint8_t i = 0; i < new_num; i++) {
            // a sensor with no smallest distance uses 0 for "no data"
            uint16_t distance_cm = distances[i] == 0 && min_distance_cm == 0 ? uint16_t(NOT_KNOWN_CM) : distances[i];
            if (setup.ignores(offset_deg + sign * i * width_deg)) {
                // the data is wrong here. It is not known, and thus not free
                distance_cm = NOT_KNOWN_CM;
            }
            has_data = has_data || distance_cm != NOT_KNOWN_CM;
            same = same && distance_cm == cm[i];
            cm[i] = distance_cm;
            obstacle = obstacle || (distance_cm <= max_distance_cm && distance_cm != NOT_KNOWN_CM);
        }
        if (!has_data) {
            // as no message: the data gets old
            return;
        }
        num = new_num;
        width = width_deg;
        offset = offset_deg;
        first = wrap_360(yaw_deg + offset_deg);
        max_cm = max_distance_cm;
        if (!same || !obstacle) {
            // no obstacle in the range gives equal messages in a correct way
            moved.zero();
            stands_still = false;
        } else if (reset_ms == last_reset_ms) {
            // the frame of the nose, as the distances. A jump of the estimate is no movement
            Vector2f step = position - last_position;
            step.rotate(radians(-yaw_deg));
            moved += step;
            stands_still = stands_still || must_change();
        }
        last_position = position;
        last_reset_ms = reset_ms;
        range = setup.range_m(max_distance_cm * 0.01f);
        last_ms = now_ms;
        count++;
    }

    bool good(uint32_t now_ms) const { return count > 0 && now_ms - last_ms <= OLD_MS; }
    bool plausible() const { return !stands_still; }
    uint32_t messages() const { return count; }
    float range_m() const { return range; }

    // The vehicle can turn, so that its data has the direction bearing_deg.
    // Then angle_deg is the direction from the nose that must point at it. For a
    // sensor on one side this is the middle of the directions with data.
    // False if the data is on each side: the vehicle needs no turn. Some
    // directions with no data cause a turn only if one of them is the way or
    // the nose: with no turn, WP_YAW_BEHAVIOR can turn the nose to the way
    bool turn(float bearing_deg, float &angle_deg) const
    {
        Vector2f sum;
        uint8_t known_num = 0;
        for (uint8_t i = 0; i < num; i++) {
            if (cm[i] != NOT_KNOWN_CM) {
                const float angle_rad = radians(offset + sign * i * width);
                sum += Vector2f(cosf(angle_rad), sinf(angle_rad));
                known_num++;
            }
        }
        if (known_num == 0) {
            return false;
        }
        const float nose_deg = first - offset;
        // 0 for data on each side, 0.1 for a gap of 33 degrees, 0.9 for data in 90 degrees
        const bool each_side = sum.length() / known_num < 0.1f;
        if (each_side && sees(bearing_deg, SIDE_DEG) && sees(nose_deg, SIDE_DEG)) {
            return false;
        }
        const float wanted_deg = each_side ? bearing_deg : nose_deg + degrees(sum.angle());
        float look_deg = wanted_deg;
        if (!sees(wanted_deg, SIDE_DEG)) {
            // The nearest direction with data. It has 5 degrees more on each
            // side for the error of the heading
            float least_deg = 360.0f;
            for (uint8_t i = 0; i < num; i++) {
                const float direction_deg = first + sign * i * width;
                const float away_deg = fabsf(wrap_180(direction_deg - wanted_deg));
                if (away_deg < least_deg && sees(direction_deg, SIDE_DEG + 5.0f)) {
                    least_deg = away_deg;
                    look_deg = direction_deg;
                }
            }
            if (each_side && least_deg >= 360.0f) {
                return false;
            }
        }
        angle_deg = wrap_180(look_deg - nose_deg);
        return true;
    }

    // The way in the direction bearing_deg (from north). An obstacle blocks it
    // if a part of it is less than half_width_m from the line of the flight,
    // and not farther than look_m
    Way way(float bearing_deg, float half_width_m, float look_m) const
    {
        for (uint8_t i = 0; i < num; i++) {
            if (cm[i] > max_cm || cm[i] == NOT_KNOWN_CM) {
                // free, or not known
                continue;
            }
            // the obstacle can be at each place in the angle of its distance
            const float angle_deg = MAX(fabsf(wrap_180(first + sign * i * width - bearing_deg)) - width * 0.5f, 0.0f);
            if (angle_deg >= 90.0f) {
                continue;
            }
            const float distance_m = cm[i] * 0.01f;
            if (distance_m * sinf(radians(angle_deg)) <= half_width_m &&
                distance_m * cosf(radians(angle_deg)) <= look_m) {
                return Way::BLOCKED;
            }
        }
        return sees(bearing_deg, SIDE_DEG) ? Way::FREE : Way::NOT_KNOWN;
    }

private:
    // the angle on each side of the flight that must have data
    static constexpr float SIDE_DEG = 10.0f;
    // A change of the distance that each sensor shows. It is more than the step of a coarse sensor, and less than the
    // flight back (RTL_OBS_BACK, 5 m)
    static constexpr float CHANGE_M = 3.0f;
    // the error of the heading and of the mount of the sensor
    static constexpr float DIRECTION_ERROR_DEG = 5.0f;

    // The distance number i. The data of each side is a circle
    uint16_t at(int16_t i) const
    {
        if ((num + 1) * width > 360.0f) {
            return cm[(i + num) % num];
        }
        return i >= 0 && i < num ? cm[i] : uint16_t(NOT_KNOWN_CM);
    }

    // the distance number i is an obstacle in the range, farther away than distance_cm
    bool farther(int16_t i, uint16_t distance_cm) const
    {
        const uint16_t there_cm = at(i);
        return there_cm != NOT_KNOWN_CM && there_cm <= max_cm && there_cm > distance_cm;
    }

    // The movement since the data is equal changes the distance of a surface by this length at least. The surface is
    // square to the direction number i, with an error of half its width and of the heading
    float change_m(int16_t i) const
    {
        const float angle_rad = radians(sign * i * width + offset);
        const Vector2f direction(cosf(angle_rad), sinf(angle_rad));
        const float error_rad = radians(width * 0.5f + DIRECTION_ERROR_DEG);
        return fabsf(moved * direction) * cosf(error_rad) - fabsf(moved % direction) * sinf(error_rad);
    }

    // True if correct data cannot be equal after the movement. A flight along a wall does not change the distances, also
    // not in a corridor. But the vehicle sees a wall square at the smallest distance. If the vehicle flies to this place or
    // away from it, the distance changes. The direction on each side must have an obstacle too, farther away. Without it
    // the direction can be the end of a wall that is parallel to the flight, or the end of the view
    bool must_change() const
    {
        uint8_t equal_num = 0;
        for (uint8_t i = 0; i < num; i++) {
            equal_num += cm[i] == cm[0] ? 1 : 0;
        }
        if (equal_num == num) {
            // the same distance in each direction: each movement changes it
            return (num + 1) * width > 360.0f && moved.length() >= CHANGE_M;
        }
        for (uint8_t i = 0; i < num; i++) {
            if (!farther(i - 1, cm[i])) {
                continue;
            }
            // a coarse sensor gives equal distances next to the smallest one: each can be the correct direction
            float least_m = change_m(i);
            int16_t end = i + 1;
            while (at(end) == cm[i]) {
                least_m = MIN(least_m, change_m(end));
                end++;
            }
            if (farther(end, cm[i]) && least_m >= CHANGE_M) {
                return true;
            }
        }
        return false;
    }

    // the data has the direction and each direction up to side_deg on each side
    bool sees(float bearing_deg, float side_deg) const
    {
        if (num == 0) {
            // before the first message width is 0
            return false;
        }
        // one step in each distance, and the end of the angle after the loop
        const uint8_t steps = uint8_t(ceilf(2.0f * side_deg / width));
        for (uint8_t i = 0; i < steps; i++) {
            if (!known(bearing_deg + (i * width - side_deg))) {
                return false;
            }
        }
        return known(bearing_deg + side_deg);
    }

    bool known(float bearing_deg) const
    {
        const uint16_t i = uint16_t(wrap_360(sign * (bearing_deg - first) + width * 0.5f) / width);
        return i < num && cm[i] != NOT_KNOWN_CM;
    }

    uint16_t cm[NUM] {};
    uint8_t num = 0;
    float width = 0;
    float sign = 1;             // -1 for a sensor that is upside down
    float offset = 0;           // the direction of the first distance, from the nose
    float first = 0;            // the same, from north
    uint16_t max_cm = 0;        // the range of the message
    float range = 0;            // the reliable range in m
    uint32_t last_ms = 0;
    uint32_t count = 0;
    Vector2f last_position;
    uint32_t last_reset_ms = 0;
    Vector2f moved;             // the movement since the present distances came first, from the nose
    bool stands_still = false;
};

/*
  Vortex: the last places of the vehicle, so that it can fly some metres back
  on its own track before it climbs. The positions are in m from the origin.
 */
class AC_Avoid_ReturnTrack
{
public:
    static constexpr uint8_t NUM = 16;

    void reset() { count = 0; }

    // Call it some times each second. goes_back: the vehicle flies back on the
    // track. The track then becomes shorter
    void add(const Vector2f &position, bool goes_back)
    {
        if (goes_back) {
            while (count > 0 && (at(0) - position).length() < 1.5f) {
                count--;
            }
            return;
        }
        if (count > 0) {
            const float step = (at(0) - position).length();
            if (step < 1.0f) {
                return;
            }
            if (step > 20.0f) {
                // the position estimate jumped: the old places are wrong
                reset();
            }
        }
        if (count == NUM) {
            for (uint8_t i = 1; i < NUM; i++) {
                places[i - 1] = places[i];
            }
            count--;
        }
        places[count++] = position;
    }

    // A place on the track, distance_m or less from the position. The straight
    // line to it stays 1 m or less from the track. False if there is none
    bool back(const Vector2f &position, float distance_m, Vector2f &place) const
    {
        if (!is_positive(distance_m)) {
            // RTL_OBS_BACK 0: no flight back
            return false;
        }
        bool found = false;
        for (uint8_t i = 0; i < count; i++) {
            const Vector2f to = at(i) - position;
            const float length = to.length();
            if (length < 1.0f) {
                continue;
            }
            const Vector2f direction = to / length;
            const float use = MIN(length, distance_m);
            for (uint8_t j = 0; j < i; j++) {
                const Vector2f between = at(j) - position;
                const float along = between * direction;
                if (along < -0.5f || (between - direction * along).length() > 1.0f) {
                    // the track has a turn here
                    return found;
                }
            }
            place = position + direction * use;
            found = true;
            if (length >= distance_m) {
                break;
            }
        }
        return found;
    }

private:
    // 0 is the newest place
    const Vector2f &at(uint8_t i) const { return places[count - 1 - i]; }

    Vector2f places[NUM];
    uint8_t count = 0;
};

/*
  Vortex: the checks of a way around an obstacle that the companion proposes.
  The points are north, east and down in m from the origin.
 */
class AC_Avoid_ReturnPath
{
public:
    static constexpr uint8_t POINTS = 5;        // the points of one message
    static constexpr float STEP_M = 2.5f;       // the distance between two fence checks

    // the numbers are a part of VX_RETURN: do not change them
    enum class Result : uint8_t {
        NONE = 0,
        ACCEPTED = 1,
        FORM = 2,           // the count of the points, or a number that is not finite
        HEIGHT = 3,
        LENGTH = 4,
        NOT_NEARER = 5,
        FENCE = 6,
        WAY = 7,            // the distances do not show a free first leg
    };

    // CR-0023: true if the companion sent the way in the present wait. A late way
    // of the try before must not pass. time_us is the time in the message.
    // boot_us and utc_us are the clocks of the vehicle, utc_us is 0 if it is not
    // known. wait_ms is the time since the start of the wait. The gate of the
    // companion already refused a message that is older than 1 s
    static bool in_wait(uint64_t time_us, uint64_t boot_us, uint64_t utc_us, uint32_t wait_ms)
    {
        const uint64_t clock_us = time_us > boot_us + 1000000ULL ? utc_us : boot_us;
        return clock_us != 0 && time_us + wait_ms * 1000ULL >= clock_us;
    }

    // the end of a way is so much nearer to the return point. radius_m is WP_RADIUS_M
    static float nearer_m(float radius_m) { return MAX(2.0f * radius_m, 5.0f); }

    // the length of a way in m
    static float length(const Vector3f *points, uint8_t count, const Vector3f &here)
    {
        float all_m = 0;
        for (uint8_t i = 0; i < count; i++) {
            all_m += (points[i] - (i == 0 ? here : points[i - 1])).length();
        }
        return all_m;
    }

    // here: the position of the vehicle. home: the return point. best_m: the
    // smallest distance to the return point that the vehicle had at a stop.
    // up_min_m and up_max_m: the heights above the origin that are permitted.
    // way_max_m: RTL_OBS_WAY. nearer: nearer_m()
    static Result check(const Vector3f *points, uint8_t count, const Vector3f &here, const Vector2f &home,
                        float best_m, float up_min_m, float up_max_m, float way_max_m, float nearer)
    {
        if (count < 1 || count > POINTS) {
            return Result::FORM;
        }
        for (uint8_t i = 0; i < count; i++) {
            if (points[i].is_nan() || points[i].is_inf()) {
                return Result::FORM;
            }
        }
        for (uint8_t i = 0; i < count; i++) {
            const float up_m = -points[i].z;
            if (up_m < up_min_m || up_m > up_max_m) {
                return Result::HEIGHT;
            }
        }
        if (length(points, count, here) > way_max_m) {
            return Result::LENGTH;
        }
        if ((points[count - 1].xy() - home).length() > best_m - nearer) {
            return Result::NOT_NEARER;
        }
        return Result::ACCEPTED;
    }

    // The place number index on the way, for the fence check. False after the
    // last one. The vehicle checks one place in each loop
    static bool place(const Vector3f *points, uint8_t count, const Vector3f &here, uint16_t index, Vector3f &p)
    {
        float left_m = index * STEP_M;
        Vector3f from = here;
        for (uint8_t i = 0; i < count; i++) {
            const Vector3f leg = points[i] - from;
            const float leg_m = leg.length();
            if (left_m < leg_m) {
                p = from + leg * (left_m / leg_m);
                return true;
            }
            left_m -= leg_m;
            from = points[i];
        }
        if (left_m < STEP_M) {
            // the end of the way
            p = from;
            return true;
        }
        return false;
    }
};
