/*
  Vortex: the data for the Return around obstacles (owner rulings of
  2026-12-24): the distances, the track back, and the checks of a way of the
  companion. test_return.cpp has the decisions.
 */
#include <AP_gtest.h>

#include <fenv.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AC_Avoidance/AC_Avoid_ReturnView.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Avoid_ReturnView View;
typedef AP_Proximity_MAV_Setup Sensor;
typedef AC_Avoid_ReturnView::Way Way;
typedef AC_Avoid_ReturnTrack Track;
typedef AC_Avoid_ReturnPath Path;
typedef AC_Avoid_ReturnPath::Result Result;

static const uint16_t MAX_CM = 3000;
static const uint16_t FREE_CM = MAX_CM + 1;

// a sensor with no turn, no limit of its range and no ignore zone
static Sensor mount(bool upside_down)
{
    Sensor sensor_setup;
    sensor_setup.upside_down = upside_down;
    return sensor_setup;
}

// ---------------------------------------------------------------------
// the data
// ---------------------------------------------------------------------

class ReturnView : public ::testing::Test
{
protected:
    void SetUp() override { fill(FREE_CM); }
    void fill(uint16_t value)
    {
        for (uint8_t i = 0; i < 72; i++) {
            cm[i] = value;
        }
    }
    void send(float yaw = 0, const Vector2f &position = Vector2f())
    {
        view.set(1000, cm, 5, 0, mount(false), 20, MAX_CM, yaw, position, 0);
    }
    uint16_t cm[72];
    View view;
};

TEST_F(ReturnView, NoDataIsNotFree)
{
    EXPECT_FALSE(view.good(0));
    EXPECT_FALSE(view.good(1000));
    EXPECT_EQ(Way::NOT_KNOWN, view.way(0, 2, 100));
}

TEST_F(ReturnView, Age)
{
    send();
    EXPECT_TRUE(view.good(1000));
    EXPECT_TRUE(view.good(1500));
    EXPECT_FALSE(view.good(1501));
    EXPECT_FLOAT_EQ(view.range_m(), 30);
}

TEST_F(ReturnView, FreeBlockedNotKnown)
{
    send();
    for (uint16_t a = 0; a < 360; a += 7) {
        EXPECT_EQ(Way::FREE, view.way(a, 2, 100)) << a;
    }
    // 10 m to the east. The distance number 18 has the angles from 87.5 to 92.5 degrees
    cm[18] = 1000;
    send();
    EXPECT_EQ(Way::BLOCKED, view.way(90, 2, 100));
    // the obstacle is farther away than the goal
    EXPECT_EQ(Way::FREE, view.way(90, 2, 9.9f));
    EXPECT_EQ(Way::BLOCKED, view.way(90, 2, 10.1f));
    // the edge at 87.5 degrees is 2 m from the line of the flight at a bearing of 76 degrees
    EXPECT_EQ(Way::BLOCKED, view.way(76.5f, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(75.5f, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(270, 2, 100));
    // one direction has no data
    fill(FREE_CM);
    cm[18] = 65535;
    send();
    EXPECT_EQ(Way::NOT_KNOWN, view.way(90, 2, 100));
    EXPECT_EQ(Way::NOT_KNOWN, view.way(81, 2, 100));
    EXPECT_EQ(Way::NOT_KNOWN, view.way(99, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(75, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(105, 2, 100));
    // an obstacle is more important than a direction with no data
    cm[17] = 500;
    send();
    EXPECT_EQ(Way::BLOCKED, view.way(90, 2, 100));
    // the largest distance is an obstacle
    fill(FREE_CM);
    cm[0] = MAX_CM;
    send();
    EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
}

TEST_F(ReturnView, NearOnTheSide)
{
    // a wall on the right side, 1.5 m away: the vehicle would touch it
    cm[18] = 150;
    send();
    EXPECT_EQ(Way::BLOCKED, view.way(10, 2, 100));
    // straight ahead: the edge at 87.5 degrees is 1.4986 m from the line
    EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
    // away from it
    EXPECT_EQ(Way::FREE, view.way(270, 2, 100));
    // 2.1 m is sufficient
    cm[18] = 210;
    send();
    EXPECT_EQ(Way::FREE, view.way(0, 2, 100));
}

// an obstacle nearer than the range of the sensor blocks the way
TEST_F(ReturnView, VeryNearBlocks)
{
    for (const uint16_t near_cm : { 0, 1, 19 }) {
        fill(FREE_CM);
        cm[0] = near_cm;
        send();
        EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100)) << near_cm;
        fill(near_cm);
        send();
        EXPECT_EQ(Way::BLOCKED, view.way(180, 2, 100)) << near_cm;
    }
}

// An angle that is not a number gives no direction: the message has no effect, and the data gets old
TEST_F(ReturnView, AngleThatIsNotFinite)
{
    cm[0] = 1000;
    send();
    ASSERT_EQ(1U, view.messages());
    fill(FREE_CM);
    for (const float offset : { NAN, INFINITY, -INFINITY }) {
        view.set(1400, cm, 5, offset, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
        EXPECT_EQ(1U, view.messages());
        EXPECT_FALSE(view.good(1501));
        EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
        float angle = 0;
        EXPECT_FALSE(view.turn(90, angle));
        EXPECT_FLOAT_EQ(0, angle);
    }
    // the first message
    View other;
    other.set(1000, cm, 5, NAN, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_FALSE(other.good(1000));
    // the next correct message operates
    view.set(1600, cm, 5, 0, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_TRUE(view.good(1600));
    EXPECT_EQ(Way::FREE, view.way(0, 2, 100));
}

TEST_F(ReturnView, HeadingAndOffset)
{
    cm[0] = 1000;
    send(90);
    EXPECT_EQ(Way::BLOCKED, view.way(90, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(0, 2, 100));
    // a sensor that sees 90 degrees around the nose: 72 distances of 1.25 degrees
    fill(FREE_CM);
    view.set(1000, cm, 1.25f, -45, mount(false), 20, MAX_CM, 90, Vector2f(), 0);
    EXPECT_EQ(Way::FREE, view.way(90, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(60, 2, 100));
    EXPECT_EQ(Way::NOT_KNOWN, view.way(50, 2, 100));
    EXPECT_EQ(Way::NOT_KNOWN, view.way(0, 2, 100));
    EXPECT_EQ(Way::NOT_KNOWN, view.way(270, 2, 100));
    // the limits of the angle: 45 degrees gives 8 distances
    view.set(1000, cm, 45, 0, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::FREE, view.way(350, 2, 100));
    // a wrong width changes nothing
    const uint32_t before = view.messages();
    view.set(1000, cm, 0, 0, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    view.set(1000, cm, 46, 0, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    // SITL stops at a floating point exception. volatile: the compiler must not calculate the result
    volatile float width;
    for (const float bad : { NAN, INFINITY, -INFINITY }) {
        width = bad;
        feclearexcept(FE_INVALID);
        view.set(1000, cm, width, 0, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
    }
    feclearexcept(FE_INVALID);
    EXPECT_EQ(before, view.messages());
}

// a sensor with no smallest distance uses 0 for "no data": it is not an obstacle, and it is not free
TEST_F(ReturnView, ZeroWithNoSmallestDistance)
{
    cm[0] = 0;
    view.set(1000, cm, 5, 0, mount(false), 0, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::NOT_KNOWN, view.way(0, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(90, 2, 100));
    cm[0] = 1;
    view.set(1000, cm, 5, 0, mount(false), 0, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
}

// the companion sends 1 cm or more as its smallest distance: then 0 is an obstacle that touches the sensor
TEST_F(ReturnView, ZeroWithTheSmallestDistance)
{
    cm[0] = 0;
    view.set(1000, cm, 5, 0, mount(false), 1, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
}

// each range of a sensor, also the largest one of the message
TEST_F(ReturnView, EachRange)
{
    for (const uint16_t max_cm : { 1, 40, 200, 499, 20000, 65535 }) {
        fill(65535);
        view.set(1000, cm, 5, 0, mount(false), 0, max_cm, 0, Vector2f(), 0);
        EXPECT_EQ(Way::NOT_KNOWN, view.way(0, 2, 1000)) << max_cm;
        // data in the south only: the north is not known, and it is no obstacle in 655 m
        cm[36] = 1;
        view.set(1000, cm, 5, 0, mount(false), 0, max_cm, 0, Vector2f(), 0);
        EXPECT_EQ(Way::NOT_KNOWN, view.way(0, 2, 1000)) << max_cm;
        cm[0] = max_cm == 65535 ? 65534 : max_cm;
        view.set(1000, cm, 5, 0, mount(false), 0, max_cm, 0, Vector2f(), 0);
        EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 1000)) << max_cm;
        EXPECT_FLOAT_EQ(view.range_m(), max_cm * 0.01f);
    }
}

// A distance with no data makes the way "not known" if a part of it is in the 10 degrees on each side of the way
TEST_F(ReturnView, EachDistanceOnTheSides)
{
    for (const float width : { 5.0f, 6.0f, 360.0f / 49, 7.5f, 8.0f, 10.0f, 12.0f, 15.0f, 18.0f, 22.5f, 24.0f, 30.0f, 45.0f }) {
        const uint8_t num = uint8_t(360.0f / width + 0.5f);
        for (uint8_t i = 0; i < num; i++) {
            fill(FREE_CM);
            cm[i] = 65535;
            view.set(1000, cm, width, 0, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
            const float gap = fabsf(wrap_180(i * width)) - width * 0.5f - 10.0f;
            if (fabsf(gap) < 0.01f) {
                // the edge of the distance is the edge of the 10 degrees
                continue;
            }
            EXPECT_EQ(gap < 0 ? Way::NOT_KNOWN : Way::FREE, view.way(0, 2, 100)) << width << " " << int(i);
        }
    }
}

// The data tells where the sensor looks. The code has no direction of its own
TEST_F(ReturnView, TurnToTheSensor)
{
    float sensor = -500;
    // no message
    EXPECT_FALSE(view.turn(0, sensor));
    // data on each side, with different widths: no turn
    for (const float width : { 5.0f, 10.0f, 45.0f }) {
        view.set(1000, cm, width, 0, mount(false), 20, MAX_CM, 30, Vector2f(), 0);
        EXPECT_FALSE(view.turn(200, sensor)) << width;
    }
    // 90 degrees of data in each direction of the vehicle: always a turn, also when the data has the way
    for (const float middle : { 0.0f, 90.0f, 180.0f, -90.0f }) {
        view.set(1000, cm, 1.25f, middle - 44.375f, mount(false), 20, MAX_CM, 30, Vector2f(), 0);
        ASSERT_TRUE(view.turn(200, sensor)) << middle;
        EXPECT_NEAR(wrap_180(sensor - middle), 0, 0.1f) << middle;
        ASSERT_TRUE(view.turn(30 + middle, sensor)) << middle;
        // after this turn the data has the way
        view.set(1000, cm, 1.25f, middle - 44.375f, mount(false), 20, MAX_CM, 200 - sensor, Vector2f(), 0);
        EXPECT_EQ(Way::FREE, view.way(200, 2, 100)) << middle;
    }
    // some directions with no data: a turn only if one of them is the way
    cm[18] = 65535;
    cm[40] = 65535;
    send();
    EXPECT_FALSE(view.turn(0, sensor));
    EXPECT_FALSE(view.turn(140, sensor));
    EXPECT_TRUE(view.turn(90, sensor));
    // no direction has data
    fill(65535);
    send();
    EXPECT_FALSE(view.turn(0, sensor));
}

// The angle of a distance is the same as in AP_Proximity_MAV, which LOITER uses: PRXn_YAW_CORR and the offset of the
// message, and with PRXn_ORIENT upside down the angles go counterclockwise
TEST_F(ReturnView, MountOfTheSensor)
{
    for (const float width : { 5.0f, 7.5f, 30.0f }) {
        for (const float correction : { 0.0f, 90.0f, -37.0f, 180.0f }) {
            for (const float message_offset : { 0.0f, 20.0f }) {
                for (const bool upside_down : { false, true }) {
                    for (uint8_t i = 0; i < uint8_t(360 / width); i += 5) {
                        fill(FREE_CM);
                        cm[i] = 1000;
                        view.set(1000, cm, width, message_offset + correction, mount(upside_down), 20, MAX_CM, 50, Vector2f(), 0);
                        // the lines of AP_Proximity_MAV::handle_obstacle_distance_msg()
                        float increment = width;
                        if (upside_down) {
                            increment *= -1;
                        }
                        const float loiter_deg = wrap_360(float(i) * increment + wrap_360(correction + message_offset));
                        EXPECT_EQ(Way::BLOCKED, view.way(50 + loiter_deg, 1, 100)) << width << " " << correction << " " << message_offset << " " << upside_down << " " << int(i);
                        // 60 degrees to each side it is free
                        EXPECT_EQ(Way::FREE, view.way(50 + loiter_deg + 60, 1, 100)) << width << " " << correction << " " << message_offset << " " << upside_down << " " << int(i);
                        EXPECT_EQ(Way::FREE, view.way(50 + loiter_deg - 60, 1, 100)) << width << " " << correction << " " << message_offset << " " << upside_down << " " << int(i);
                    }
                }
            }
        }
    }
    // a sensor turned 90 degrees to the right: its first distance is on the right side of the vehicle
    fill(FREE_CM);
    cm[0] = 1000;
    view.set(1000, cm, 5, 90, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(90, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(0, 2, 100));
    // upside down: the distance number 18 (90 degrees) is on the left side
    fill(FREE_CM);
    cm[18] = 1000;
    view.set(1000, cm, 5, 0, mount(true), 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(270, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(90, 2, 100));
}

// a direction with no data, and the turn of a sensor that sees 90 degrees, with each mount
TEST_F(ReturnView, NotKnownAndTurnWithTheMount)
{
    cm[18] = 65535;
    view.set(1000, cm, 5, 0, mount(true), 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::NOT_KNOWN, view.way(270, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(90, 2, 100));
    // 72 distances of 1.25 degrees from the first one counterclockwise: the middle is 44.4 degrees to the left of it
    fill(FREE_CM);
    float sensor = -500;
    view.set(1000, cm, 1.25f, 90, mount(true), 20, MAX_CM, 0, Vector2f(), 0);
    ASSERT_TRUE(view.turn(200, sensor));
    EXPECT_NEAR(sensor, 90 - 44.375f, 0.1f);
    view.set(1000, cm, 1.25f, 90, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    ASSERT_TRUE(view.turn(200, sensor));
    EXPECT_NEAR(sensor, 90 + 44.375f, 0.1f);
}

// PRXn_YAW_CORR has the same effect as the offset of the message
TEST_F(ReturnView, YawCorrection)
{
    Sensor sensor_setup;
    sensor_setup.yaw_correction_deg = 90;
    cm[0] = 1000;
    view.set(1000, cm, 5, 20, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(110, 1, 100));
    EXPECT_EQ(Way::FREE, view.way(20, 1, 100));
    EXPECT_EQ(Way::FREE, view.way(90, 1, 100));
}

// the speed of the Return comes from range_m(). An obstacle that is farther away than PRXn_MAX blocks the way
TEST_F(ReturnView, ReliableRange)
{
    Sensor sensor_setup;
    sensor_setup.max_m = 12;
    view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_FLOAT_EQ(view.range_m(), 12);
    EXPECT_EQ(Way::FREE, view.way(0, 2, 100));
    cm[0] = 2500;
    view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
    // the message has the smaller range
    sensor_setup.max_m = 40;
    view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_FLOAT_EQ(view.range_m(), 30);
}

// A part of the airframe is 0.4 m from the sensor, on the right side. It blocks each way that is less than 90 degrees from
// it. With an ignore zone this direction is not known, and the other directions are free
TEST_F(ReturnView, AirframeInTheView)
{
    Sensor sensor_setup;
    cm[17] = cm[18] = cm[19] = 40;
    view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
    EXPECT_EQ(Way::BLOCKED, view.way(90, 2, 100));
    sensor_setup.ignore_angle_deg[1] = 90;
    sensor_setup.ignore_width_deg[1] = 20;
    view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::NOT_KNOWN, view.way(90, 2, 100));
    EXPECT_EQ(Way::NOT_KNOWN, view.way(72, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(0, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(180, 2, 100));
    // an obstacle outside the zone still blocks
    cm[0] = 1000;
    view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::BLOCKED, view.way(0, 2, 100));
    // the zone is from the nose, and not from the first distance or from north
    fill(FREE_CM);
    cm[0] = 40;
    view.set(1000, cm, 5, 90, sensor_setup, 20, MAX_CM, 45, Vector2f(), 0);
    EXPECT_EQ(Way::NOT_KNOWN, view.way(135, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(45, 2, 100));
    // the same with a sensor that is upside down
    fill(FREE_CM);
    cm[54] = 40;
    sensor_setup.upside_down = true;
    view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_EQ(Way::NOT_KNOWN, view.way(90, 2, 100));
    EXPECT_EQ(Way::FREE, view.way(270, 2, 100));
}

// a part of the airframe always has the same distance. In a zone it does not make the data "not plausible"
TEST_F(ReturnView, AirframeIsNotDataThatStandsStill)
{
    Sensor sensor_setup;
    cm[17] = cm[19] = 41;
    cm[18] = 40;
    for (const float width : { 0.0f, 20.0f }) {
        sensor_setup.ignore_angle_deg[0] = 90;
        sensor_setup.ignore_width_deg[0] = width;
        view = View();
        view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
        view.set(1000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(0, 11), 0);
        EXPECT_EQ(width > 0, view.plausible()) << width;
    }
}

// the zones have each direction: this is the same as no message
TEST_F(ReturnView, OnlyIgnoredDirections)
{
    Sensor sensor_setup;
    send();
    for (uint8_t i = 0; i < 4; i++) {
        sensor_setup.ignore_angle_deg[i] = i * 90;
        sensor_setup.ignore_width_deg[i] = 95;
    }
    const uint32_t before = view.messages();
    view.set(2000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_FALSE(view.good(2000));
    EXPECT_EQ(before, view.messages());
    EXPECT_EQ(Way::NOT_KNOWN, view.way(0, 2, 100));
    // one direction with data is a message
    sensor_setup.ignore_width_deg[1] = 0;
    view.set(2000, cm, 5, 0, sensor_setup, 20, MAX_CM, 0, Vector2f(), 0);
    EXPECT_TRUE(view.good(2000));
}

// After the turn of the vehicle the way has data, also with zones. A turn that WP_YAW_BEHAVIOR makes must not put a zone
// into the way
TEST_F(ReturnView, TurnWithZones)
{
    const struct {
        float angle[2];
        float width[2];
        float offset;       // of a sensor with 72 distances of the width step
        float step;
    } cases[] = {
        { { 90, 270 }, { 20, 20 }, 0, 5 },          // two sides: the zones have no middle
        { { 0, 180 }, { 40, 20 }, 0, 5 },           // the nose and the tail
        { { 0, 0 }, { 30, 0 }, 0, 5 },              // the nose
        { { 180, 0 }, { 30, 0 }, 0, 5 },            // the tail
        { { 0, 0 }, { 10, 0 }, -45, 1.25f },        // the middle of a sensor that sees 90 degrees
        { { 90, 0 }, { 10, 0 }, 45, 1.25f },        // the same on the right side
    };
    for (const auto &c : cases) {
        Sensor sensor_setup;
        for (uint8_t i = 0; i < 2; i++) {
            sensor_setup.ignore_angle_deg[i] = c.angle[i];
            sensor_setup.ignore_width_deg[i] = c.width[i];
        }
        for (uint16_t bearing = 0; bearing < 360; bearing += 6) {
            const float yaw = 30;
            view.set(1000, cm, c.step, c.offset, sensor_setup, 20, MAX_CM, yaw, Vector2f(), 0);
            float sensor = -500;
            if (!view.turn(bearing, sensor)) {
                // the present heading, and the nose to the way
                EXPECT_EQ(Way::FREE, view.way(bearing, 2, 100)) << c.angle[0] << " " << c.offset << " " << bearing;
                sensor = 0;
            }
            // the heading has an error of 2 degrees
            for (const float error : { -2.0f, 0.0f, 2.0f }) {
                view.set(1000, cm, c.step, c.offset, sensor_setup, 20, MAX_CM, bearing - sensor + error, Vector2f(), 0);
                const bool edge = fabsf(wrap_180(bearing - yaw - sensor)) < 0.01f;
                if (edge && !is_zero(error)) {
                    // the vehicle keeps its heading: its way can be at the edge of the data
                    continue;
                }
                EXPECT_EQ(Way::FREE, view.way(bearing, 2, 100)) << c.angle[0] << " " << c.offset << " " << bearing << " " << error;
            }
        }
    }
    // a gap of 5 degrees that is 5 degrees from the way
    cm[1] = 65535;
    send();
    EXPECT_EQ(Way::NOT_KNOWN, view.way(0, 2, 100));
}

// The data stands still: it is equal after a movement that must change it. A flight along a wall gives equal data too
TEST_F(ReturnView, DataThatStandsStill)
{
    cm[71] = cm[1] = 1010;
    cm[0] = 1000;
    send(0, Vector2f(0, 0));
    send(0, Vector2f(2.9f, 0));
    EXPECT_TRUE(view.plausible());
    send(0, Vector2f(3.1f, 0));
    EXPECT_FALSE(view.plausible());
    // It stays so until the data changes, also at the first place
    send(0, Vector2f(0, 0));
    EXPECT_FALSE(view.plausible());
    cm[0] = 1001;
    send(0, Vector2f(0, 0));
    EXPECT_TRUE(view.plausible());
    // away from the obstacle
    send(0, Vector2f(-3.1f, 0));
    EXPECT_FALSE(view.plausible());
    // free in each direction is correct in open space
    fill(FREE_CM);
    send(0, Vector2f());
    send(0, Vector2f(100, 0));
    EXPECT_TRUE(view.plausible());
    cm[3] = 65535;
    send(0, Vector2f(0, 0));
    send(0, Vector2f(100, 0));
    EXPECT_TRUE(view.plausible());
    // The movement counts from the first equal message: 2 m, a change, and 2 m more are not 4 m. A new view, because the
    // movement from above is in the opposite direction and would hide the error
    view = View();
    cm[2] = cm[4] = 1010;
    cm[3] = 1000;
    send(0, Vector2f(100, 0));
    send(0, Vector2f(102, 0));
    EXPECT_TRUE(view.plausible());
    cm[3] = 1001;
    send(0, Vector2f(102, 0));
    send(0, Vector2f(104, 0));
    EXPECT_TRUE(view.plausible());
}

// A jump of the position estimate is no movement: the vehicle holds, and correct data is equal
TEST_F(ReturnView, JumpOfThePosition)
{
    cm[71] = cm[1] = 1010;
    cm[0] = 1000;
    view.set(1000, cm, 5, 0, mount(false), 20, MAX_CM, 0, Vector2f(), 0);
    view.set(1100, cm, 5, 0, mount(false), 20, MAX_CM, 0, Vector2f(20, 0), 1050);
    EXPECT_TRUE(view.plausible());
    // the movement after the jump counts
    view.set(1200, cm, 5, 0, mount(false), 20, MAX_CM, 0, Vector2f(22.9f, 0), 1050);
    EXPECT_TRUE(view.plausible());
    view.set(1300, cm, 5, 0, mount(false), 20, MAX_CM, 0, Vector2f(23.1f, 0), 1050);
    EXPECT_FALSE(view.plausible());
}

// false data: the same distance in each direction. Each movement must change it, and a hover does not
TEST_F(ReturnView, SameDistanceInEachDirection)
{
    for (uint16_t bearing = 0; bearing < 360; bearing += 30) {
        fill(50);
        view = View();
        const Vector2f direction(cosf(radians(bearing)), sinf(radians(bearing)));
        send(0, Vector2f());
        send(0, direction * 2.9f);
        EXPECT_TRUE(view.plausible());
        send(0, direction * 3.1f);
        EXPECT_FALSE(view.plausible()) << bearing;
    }
    // the same with data in 90 degrees only: this can be the end of the view
    fill(50);
    view = View();
    for (const float north : { 0.0f, 20.0f }) {
        view.set(1000, cm, 1.25f, 0, mount(false), 20, MAX_CM, 0, Vector2f(north, 0), 0);
        EXPECT_TRUE(view.plausible());
    }
    fill(65535);
    for (uint8_t i = 0; i < 18; i++) {
        cm[i] = 50;
    }
    view = View();
    send(0, Vector2f());
    send(0, Vector2f(20, 20));
    EXPECT_TRUE(view.plausible());
}

// The movement is from north, and the distances are from the nose, with the mount of the sensor. The wall is in the north
TEST_F(ReturnView, StandsStillWithTheMount)
{
    for (const bool upside_down : { false, true }) {
        for (uint16_t yaw = 0; yaw < 360; yaw += 45) {
            for (const float offset : { 0.0f, 20.0f, 90.0f }) {
                fill(FREE_CM);
                const float from_first = wrap_360((upside_down ? -1 : 1) * (0.0f - yaw - offset));
                const uint8_t square = uint8_t(from_first / 5 + 0.5f) % 72;
                cm[square] = 1000;
                cm[(square + 1) % 72] = cm[(square + 71) % 72] = 1010;
                for (const Vector2f &to : { Vector2f(4, 0), Vector2f(-4, 0), Vector2f(0, 30), Vector2f(0, -30) }) {
                    view = View();
                    view.set(1000, cm, 5, offset, mount(upside_down), 20, MAX_CM, yaw, Vector2f(), 0);
                    view.set(1000, cm, 5, offset, mount(upside_down), 20, MAX_CM, yaw, to, 0);
                    EXPECT_EQ(is_zero(to.x), view.plausible()) << upside_down << " " << yaw << " " << offset << " " << to.x;
                }
            }
        }
    }
}

// A sensor with coarse steps in a place with walls. The numbers are north and east in m. The vehicle starts at 0 and flies
// to the north
class ReturnStill : public ReturnView
{
protected:
    struct Line {
        Vector2f from, to;
    };
    struct Layout {
        float width;
        float first;        // the direction of the first distance from the nose
        uint8_t num;
        uint16_t step_cm;
    };
    struct Flight {
        float speed;        // -1 flies back to the south
        float length;
        float yaw_step;     // the turn in degrees for each m
        bool frozen;        // the sensor gives its first data again and again
    };

    // the distance to the nearest wall or to the column in a direction
    float look(const Vector2f &place, float angle_deg) const
    {
        const Vector2f u(cosf(radians(angle_deg)), sinf(radians(angle_deg)));
        float nearest = 1000;
        for (uint8_t i = 0; i < num_lines; i++) {
            const Vector2f line = lines[i].to - lines[i].from;
            const Vector2f there = lines[i].from - place;
            const float det = u % line;
            if (fabsf(det) < 1.0e-4f) {
                continue;
            }
            const float distance = (there % line) / det;
            const float along = (there % u) / det;
            if (distance > 0 && along >= 0 && along <= 1) {
                nearest = MIN(nearest, distance);
            }
        }
        if (radius > 0) {
            const Vector2f there = centre - place;
            const float along = there * u;
            const float rest = sq(radius) - (there.length_squared() - sq(along));
            if (along > 0 && rest >= 0) {
                nearest = MIN(nearest, along - sqrtf(rest));
            }
        }
        return nearest;
    }

    void wall(float north1, float east1, float north2, float east2)
    {
        lines[num_lines++] = { Vector2f(north1, east1), Vector2f(north2, east2) };
    }

    // the flight at which the data is not plausible, -1 for a flight with plausible data
    float found_after(const Layout &s, const Flight &f)
    {
        view = View();
        for (uint16_t i = 0; i * 0.5f <= f.length; i++) {
            const float flown = i * 0.5f;
            const Vector2f place(f.speed * flown, 0);
            const float yaw = f.yaw_step * flown;
            if (i == 0 || !f.frozen) {
                fill(65535);
                for (uint8_t j = 0; j < s.num; j++) {
                    const float distance_cm = look(place, yaw + s.first + j * s.width) * 100;
                    cm[j] = distance_cm > MAX_CM ? FREE_CM : uint16_t(distance_cm / s.step_cm + 0.5f) * s.step_cm;
                }
            }
            view.set(1000, cm, s.width, s.first, mount(false), 20, MAX_CM, yaw, place, 0);
            if (!view.plausible()) {
                return flown;
            }
        }
        return -1;
    }

    // each sensor and each step: correct data is plausible in the full flight
    void expect_correct(const char *what, float length, float yaw_step = 0)
    {
        for (const uint16_t step_cm : { 1, 5, 10 }) {
            for (const float width : { 5.0f, 10.0f, 45.0f }) {
                const Layout all { width, 0, uint8_t(360 / width), step_cm };
                EXPECT_FLOAT_EQ(-1, found_after(all, { 1, length, yaw_step, false })) << what << " " << step_cm << " " << width;
                // a sensor on one side: its view can end before the direction that is square to the wall
                for (const float first : { -45.0f, 30.0f, 75.0f }) {
                    const Layout side { width, first, uint8_t(90 / width + 1), step_cm };
                    EXPECT_FLOAT_EQ(-1, found_after(side, { 1, length, yaw_step, false })) << what << " " << step_cm << " "
                            << width << " " << first;
                }
            }
        }
    }

    // each step: data that stands still is found after at least from_m and at most to_m
    void expect_found(const char *what, float width, float speed, float from_m, float to_m, float yaw_step = 0)
    {
        for (const uint16_t step_cm : { 1, 5, 10 }) {
            const Layout all { width, 0, uint8_t(360 / width), step_cm };
            const float found = found_after(all, { speed, 60, yaw_step, true });
            EXPECT_GE(found, from_m) << what << " " << step_cm;
            EXPECT_LE(found, to_m) << what << " " << step_cm;
        }
    }

    Line lines[4];
    uint8_t num_lines = 0;
    Vector2f centre;
    float radius = 0;
};

TEST_F(ReturnStill, AlongAWall)
{
    wall(-500, 8, 500, 8);
    expect_correct("wall", 100);
    expect_correct("wall, slow turn", 100, 0.5f);
}

// a coarse sensor gives the same smallest distance in 25 degrees
TEST_F(ReturnStill, AlongANearWall)
{
    wall(-500, 2, 500, 2);
    expect_correct("near wall", 100);
}

TEST_F(ReturnStill, Corridor)
{
    wall(-500, 5, 500, 5);
    wall(-500, -7, 500, -7);
    expect_correct("corridor", 100);
}

TEST_F(ReturnStill, Corner)
{
    wall(-500, 8, 40, 8);
    wall(40, 8, 40, -500);
    expect_correct("corner", 35);
}

TEST_F(ReturnStill, RoundObject)
{
    centre = Vector2f(50, 15);
    radius = 8;
    expect_correct("round object", 100);
}

// The start of a wall that is parallel to the flight. At 2.3 m on the side, one direction (5 degrees) sees the wall, and it
// has the same distance for 13 m. This is the smallest distance, but it is not square to the wall
TEST_F(ReturnStill, StartOfAWall)
{
    wall(63, 2.3f, 500, 2.3f);
    expect_correct("start of a wall", 60);
}

TEST_F(ReturnStill, FrozenToAWallAndBack)
{
    wall(20, -500, 20, 500);
    for (const float width : { 5.0f, 10.0f, 45.0f }) {
        expect_found("to the wall", width, 1, 3, 3.5f);
        // before the end of RTL_OBS_BACK (5 m)
        expect_found("back", width, -1, 3, 3.5f);
    }
}

// a flight along a wall to a corner: the wall in front finds it
TEST_F(ReturnStill, FrozenInACorner)
{
    wall(-500, 8, 20, 8);
    wall(20, 8, 20, -500);
    expect_found("corner", 5, 1, 3, 3.5f);
}

// 60 degrees between the flight and the direction that is square to the wall
TEST_F(ReturnStill, FrozenAtAnAngle)
{
    wall(-200, 123, 200, -108);
    expect_found("wall at an angle", 5, 1, 6, 10.5f);
}

// A flight along a wall gives equal data in a correct way too: no rule can find that it stands still. A turn helps
TEST_F(ReturnStill, FrozenAlongAWall)
{
    wall(-500, 8, 500, 8);
    const Layout all { 5, 0, 72, 5 };
    EXPECT_FLOAT_EQ(-1, found_after(all, { 1, 60, 0, true }));
    expect_found("with a turn", 5, 1, 10, 25, 2);
}

// ---------------------------------------------------------------------
// the track back
// ---------------------------------------------------------------------

TEST(ReturnTrack, Straight)
{
    Track t;
    Vector2f place;
    EXPECT_FALSE(t.back(Vector2f(), 5, place));
    for (uint8_t i = 0; i <= 40; i++) {
        t.add(Vector2f(i * 0.5f, 0), false);
    }
    // RTL_OBS_BACK 0: no flight back
    EXPECT_FALSE(t.back(Vector2f(20, 0), 0, place));
    ASSERT_TRUE(t.back(Vector2f(20, 0), 5, place));
    EXPECT_NEAR(place.x, 15, 0.01f);
    EXPECT_NEAR(place.y, 0, 0.01f);
    // steps of 3 m: the place is between two points
    t.reset();
    EXPECT_FALSE(t.back(Vector2f(20, 0), 5, place));
    for (uint8_t i = 0; i <= 6; i++) {
        t.add(Vector2f(i * 3, 0), false);
    }
    ASSERT_TRUE(t.back(Vector2f(18, 0), 5, place));
    EXPECT_NEAR(place.x, 13, 0.01f);
    // a short track
    t.reset();
    t.add(Vector2f(0, 0), false);
    t.add(Vector2f(2, 0), false);
    ASSERT_TRUE(t.back(Vector2f(3, 0), 5, place));
    EXPECT_NEAR(place.x, 0, 0.01f);
}

TEST(ReturnTrack, Turns)
{
    // to the north, then 3 m to the east: the straight line would leave the track
    Track t;
    Vector2f place;
    for (uint8_t i = 0; i <= 10; i++) {
        t.add(Vector2f(i, 0), false);
    }
    for (uint8_t i = 1; i <= 3; i++) {
        t.add(Vector2f(10, i), false);
    }
    ASSERT_TRUE(t.back(Vector2f(10, 3), 5, place));
    // each place on the line to it is 1 m or less from the corner track
    EXPECT_LT((place - Vector2f(10, 3)).length(), 4.0f);
    EXPECT_LT(place.y, 2.01f);
    // forward and back again: never a place in front of the vehicle
    t.reset();
    for (uint8_t i = 0; i <= 10; i++) {
        t.add(Vector2f(i, 0), false);
    }
    for (uint8_t i = 9; i >= 7; i--) {
        t.add(Vector2f(i, 0), false);
    }
    if (t.back(Vector2f(8, 0), 5, place)) {
        EXPECT_LT(place.x, 8);
    }
    // The old track is only in front: from 12 m back to 7 m, and the vehicle is at 8 m. The newest place is behind it.
    // The places at 9 m to 12 m are in front, and nothing is behind 7 m
    t.reset();
    for (uint8_t i = 12; i >= 7; i--) {
        t.add(Vector2f(i, 0), false);
    }
    ASSERT_TRUE(t.back(Vector2f(8, 0), 5, place));
    EXPECT_NEAR(place.x, 7, 0.01f);
    EXPECT_NEAR(place.y, 0, 0.01f);
}

TEST(ReturnTrack, BecomesShorterOnTheWayBack)
{
    Track t;
    Vector2f place;
    for (uint8_t i = 0; i <= 10; i++) {
        t.add(Vector2f(i, 0), false);
    }
    for (uint8_t i = 10; i >= 5; i--) {
        t.add(Vector2f(i, 0), true);
    }
    // the second way back goes on in the same direction
    ASSERT_TRUE(t.back(Vector2f(5, 0), 5, place));
    EXPECT_NEAR(place.x, 0, 0.01f);
}

TEST(ReturnTrack, JumpAndCapacity)
{
    Track t;
    Vector2f place;
    t.add(Vector2f(0, 0), false);
    t.add(Vector2f(5, 0), false);
    t.add(Vector2f(100, 0), false);
    EXPECT_FALSE(t.back(Vector2f(100, 0), 5, place));
    t.reset();
    for (uint16_t i = 0; i < 300; i++) {
        t.add(Vector2f(i, 0), false);
    }
    ASSERT_TRUE(t.back(Vector2f(299, 0), 5, place));
    EXPECT_NEAR(place.x, 294, 0.01f);
}

// ---------------------------------------------------------------------
// the checks of a way
// ---------------------------------------------------------------------

class ReturnPath : public ::testing::Test
{
protected:
    // the vehicle is 100 m north of the return point, 20 m high
    const Vector3f here { 100, 0, -20 };
    const Vector2f home { 0, 0 };
    Vector3f p[5] { { 100, 20, -20 }, { 80, 20, -20 }, { 80, 0, -20 }, { 70, 0, -20 }, { 60, 0, -20 } };
    Result check(uint8_t n) { return Path::check(p, n, here, home, 100, 19, 50, way_max, Path::nearer_m(2)); }
    float way_max = 200;
};

// a late way of the try before must not pass in this wait
TEST(ReturnPathTime, OnlyInThePresentWait)
{
    static const uint64_t BOOT = 100000000ULL;
    static const uint64_t UTC = 1782000000000000ULL;
    for (const uint64_t clock : { BOOT, UTC }) {
        // the wait started 0.3 s ago
        EXPECT_TRUE(Path::in_wait(clock, BOOT, UTC, 300));
        EXPECT_TRUE(Path::in_wait(clock - 299000, BOOT, UTC, 300));
        EXPECT_FALSE(Path::in_wait(clock - 301000, BOOT, UTC, 300));
        EXPECT_FALSE(Path::in_wait(clock - 1, BOOT, UTC, 0));
        // the clock of the companion is some time ahead
        EXPECT_TRUE(Path::in_wait(clock + 499000, BOOT, UTC, 300));
    }
    // the vehicle does not know the UTC time
    EXPECT_FALSE(Path::in_wait(UTC, BOOT, 0, 300));
    EXPECT_TRUE(Path::in_wait(BOOT, BOOT, 0, 300));
}

TEST_F(ReturnPath, Limits)
{
    EXPECT_EQ(Result::ACCEPTED, check(3));
    EXPECT_EQ(Result::ACCEPTED, check(5));
    EXPECT_EQ(Result::FORM, check(0));
    EXPECT_EQ(Result::FORM, check(6));
    // the end must be 5 m nearer
    EXPECT_EQ(Result::NOT_NEARER, check(1));
    p[0] = Vector3f(95.1f, 0, -20);
    EXPECT_EQ(Result::NOT_NEARER, check(1));
    p[0] = Vector3f(94.9f, 0, -20);
    EXPECT_EQ(Result::ACCEPTED, check(1));
    // the height
    p[0].z = -18.9f;
    EXPECT_EQ(Result::HEIGHT, check(1));
    p[0].z = -50.1f;
    EXPECT_EQ(Result::HEIGHT, check(1));
    p[0].z = -49.9f;
    EXPECT_EQ(Result::ACCEPTED, check(1));
    // one leg has no limit of its own. The limit is RTL_OBS_WAY
    p[0] = Vector3f(49.9f, 0, -20);
    EXPECT_EQ(Result::ACCEPTED, check(1));
    way_max = 50;
    EXPECT_EQ(Result::LENGTH, check(1));
    p[0] = Vector3f(50.1f, 0, -20);
    EXPECT_EQ(Result::ACCEPTED, check(1));
    way_max = 0;
    EXPECT_EQ(Result::LENGTH, check(1));
    // the distance that the end must be nearer
    EXPECT_FLOAT_EQ(Path::nearer_m(2), 5);
    EXPECT_FLOAT_EQ(Path::nearer_m(8), 16);
}

TEST_F(ReturnPath, AllLegs)
{
    p[0] = Vector3f(100, 49, -20);
    p[1] = Vector3f(100, 0, -20);
    p[2] = Vector3f(100, 49, -20);
    p[3] = Vector3f(100, 0, -20);
    p[4] = Vector3f(96, 0, -20);
    // 4 x 49 m and 4 m are 200 m
    EXPECT_EQ(Result::NOT_NEARER, check(5));
    p[4] = Vector3f(94, 0, -20);
    EXPECT_EQ(Result::LENGTH, check(5));
}

TEST_F(ReturnPath, Finite)
{
    for (uint8_t i = 0; i < 3; i++) {
        for (uint8_t k = 0; k < 3; k++) {
            for (const float bad : { NAN, INFINITY, -INFINITY }) {
                const Vector3f old = p[i];
                p[i][k] = bad;
                EXPECT_EQ(Result::FORM, check(3));
                p[i] = old;
            }
        }
    }
}

TEST_F(ReturnPath, EachPlace)
{
    // 20 m + 20 m + 20 m: a place each 2.5 m, and the end
    Vector3f q;
    uint16_t n = 0;
    Vector3f last = here;
    while (Path::place(p, 3, here, n, q)) {
        EXPECT_LE((q - last).length(), 2.51f) << n;
        last = q;
        n++;
        ASSERT_LT(n, 100);
    }
    EXPECT_EQ(25, n);
    EXPECT_NEAR((last - p[2]).length(), 0, 0.01f);
    // the end is also there when the length is not a multiple of 2.5 m
    p[0] = Vector3f(94, 0, -20);
    n = 0;
    while (Path::place(p, 1, here, n, q)) {
        last = q;
        n++;
        ASSERT_LT(n, 100);
    }
    EXPECT_NEAR(last.x, 94, 0.01f);
    // a point two times
    p[0] = here;
    p[1] = Vector3f(94, 0, -20);
    EXPECT_TRUE(Path::place(p, 2, here, 0, q));
    EXPECT_NEAR(q.x, 100, 0.01f);
}

AP_GTEST_MAIN()
