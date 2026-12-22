/*
  Tests for the converters of the setpoint messages (Vortex F-19): from
  the DDS message, through the front door of AP_ExternalControl, to a fake
  vehicle. Each good message must give the exact values at the vehicle.
  Each bad message must give INVALID and one count, and nothing may reach
  the vehicle.
 */
#include <AP_gtest.h>

#include <AP_DDS/AP_DDS_config.h>

#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// the code under test sends texts to the ground station
GCS_Dummy _gcs;

#if AP_DDS_ENABLED && AP_DDS_COMPANION_CONTROL_ENABLED

#include <AP_DDS/AP_DDS_ExternalControl.h>
#include <AP_DDS/AP_DDS_Frames.h>
#include <AP_ExternalControl/AP_ExternalControl.h>
#include <AP_Scheduler/AP_Scheduler.h>

using Result = AP_ExternalControl::Result;

// the converters take its semaphore
static AP_Scheduler scheduler;

static constexpr uint8_t MODE_LOITER = 5;
static constexpr uint8_t MODE_GUIDED = 4;

// values that a converter must refuse in each field of type double. 1e300
// is finite as a double and not finite as a float
static const double BAD_VALUES[] { 1e300, -1e300, 1e39, -1e39, 1e10, -1e10, 1.0e7, -1.0e7,
                                   double(INFINITY), -double(INFINITY) };

class FakeVehicle : public AP_ExternalControl
{
public:
    uint8_t mode = MODE_GUIDED;
    float yaw_rad = 0.0f;

    uint16_t calls = 0;
    Vector3f velocity;
    float yaw_rate = 0.0f;
    float airspeed = 0.0f;
    Location location;
    TrajectorySetpoint trajectory {};
    AttitudeSetpoint attitude {};

    bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads) override
    {
        calls++;
        velocity = linear_velocity_ned_ms;
        yaw_rate = yaw_rate_rads;
        return true;
    }
    bool set_airspeed(const float airspeed_ms) override
    {
        calls++;
        airspeed = airspeed_ms;
        return true;
    }
    bool set_global_position(const Location &loc) override
    {
        calls++;
        location = loc;
        return true;
    }
    bool set_trajectory(const TrajectorySetpoint &sp) override
    {
        calls++;
        trajectory = sp;
        return true;
    }
    bool set_attitude(const AttitudeSetpoint &sp) override
    {
        calls++;
        attitude = sp;
        return true;
    }
    bool in_external_control_mode() const override
    {
        return mode == MODE_GUIDED;
    }

    Status status() const
    {
        Status s {};
        get_status(s);
        return s;
    }

protected:
    bool get_vehicle_mode(uint8_t &_mode, ModeReason &_reason) const override
    {
        _mode = mode;
        _reason = ModeReason::GCS_COMMAND;
        return true;
    }
    bool companion_mode(uint8_t &_mode) const override
    {
        _mode = MODE_GUIDED;
        return true;
    }
    bool get_yaw_rad(float &_yaw_rad) const override
    {
        _yaw_rad = yaw_rad;
        return true;
    }
    bool local_position_to_location(const Vector3p &position_ned_m, Location &loc) const override
    {
        loc = Location(0, 0, 1000, Location::AltFrame::ABOVE_HOME);
        return true;
    }
    bool height_above_home_m(const Location &loc, float &height_m) const override
    {
        height_m = loc.alt * 0.01f;
        return true;
    }
    bool inside_fence(const Location &loc) const override
    {
        return true;
    }
};

class Converters : public ::testing::Test
{
protected:
    FakeVehicle vehicle;

    void SetUp() override
    {
        // no cut-off channel, no altitude floor and no watchdog
        AP_ExternalControl::Config config {};
        config.companion_enabled = true;
        config.companion_running = true;
        config.alt_min_m = -1.0f;
        vehicle.set_config(config);
        hal.util->set_soft_armed(true);
        vehicle.update();
        ASSERT_TRUE(vehicle.in_control());
        ASSERT_EQ(AP::externalcontrol(), &vehicle);
    }

    void TearDown() override
    {
        hal.util->set_soft_armed(false);
    }

    // one message that the vehicle must get
    void expect_accepted(bool result, const char *what)
    {
        accepted++;
        EXPECT_TRUE(result) << what;
        check_counts(what);
    }

    // one bad message: INVALID, one count, no call of the vehicle
    void expect_invalid(bool result, const char *what)
    {
        rejected++;
        EXPECT_FALSE(result) << what;
        EXPECT_EQ(vehicle.status().last_result, Result::INVALID) << what;
        check_counts(what);
    }

    void check_counts(const char *what)
    {
        EXPECT_EQ(vehicle.calls, accepted) << what;
        EXPECT_EQ(vehicle.status().accepted_count, accepted) << what;
        EXPECT_EQ(vehicle.status().rejected_count, rejected) << what;
    }

    template <size_t N>
    static void set_frame_id(char (&field)[N], const char *frame_id)
    {
        strncpy(field, frame_id, sizeof(field) - 1);
        field[sizeof(field) - 1] = '\0';
    }

private:
    uint16_t accepted = 0;
    uint16_t rejected = 0;
};

static void expect_vector(const Vector3f &value, float x, float y, float z)
{
    EXPECT_FLOAT_EQ(value.x, x);
    EXPECT_FLOAT_EQ(value.y, y);
    EXPECT_FLOAT_EQ(value.z, z);
}

static void set_vector(geometry_msgs_msg_Vector3 &v, double x, double y, double z)
{
    v.x = x;
    v.y = y;
    v.z = z;
}

// ---------------------------------------------------------------------------
// the velocity message
// ---------------------------------------------------------------------------

class VelocityConverter : public Converters
{
protected:
    geometry_msgs_msg_TwistStamped message(const char *frame_id, double x, double y, double z, double yaw_rate)
    {
        geometry_msgs_msg_TwistStamped msg {};
        set_frame_id(msg.header.frame_id, frame_id);
        set_vector(msg.twist.linear, x, y, z);
        msg.twist.angular.z = yaw_rate;
        return msg;
    }

    bool send(geometry_msgs_msg_TwistStamped msg)
    {
        return AP_DDS_External_Control::handle_velocity_control(msg);
    }
};

TEST_F(VelocityConverter, MapFrame)
{
    // east 1, north 2, up 3, turn to the left
    expect_accepted(send(message(MAP_FRAME, 1, 2, 3, 0.5)), "map");
    expect_vector(vehicle.velocity, 2, 1, -3);
    EXPECT_FLOAT_EQ(vehicle.yaw_rate, -0.5f);
    // each axis with the other sign
    expect_accepted(send(message(MAP_FRAME, -4, 0, 0, -0.25)), "west");
    expect_vector(vehicle.velocity, 0, -4, 0);
    EXPECT_FLOAT_EQ(vehicle.yaw_rate, 0.25f);
    expect_accepted(send(message(MAP_FRAME, 0, -5, 0, 0)), "south");
    expect_vector(vehicle.velocity, -5, 0, 0);
    expect_accepted(send(message(MAP_FRAME, 0, 0, -6, 0)), "down");
    expect_vector(vehicle.velocity, 0, 0, 6);
    // NaN for the yaw rate: no yaw control
    expect_accepted(send(message(MAP_FRAME, 1, 0, 0, NAN)), "no yaw rate");
    EXPECT_TRUE(isnan(vehicle.yaw_rate));
}

TEST_F(VelocityConverter, BodyFrame)
{
    // forward 1, left 2, up 3. The vehicle points to the north
    expect_accepted(send(message(BASE_LINK_FRAME_ID, 1, 2, 3, 0.5)), "body north");
    expect_vector(vehicle.velocity, 1, -2, -3);
    EXPECT_FLOAT_EQ(vehicle.yaw_rate, -0.5f);
    // the vehicle points to the east: forward is east, left is north
    vehicle.yaw_rad = float(M_PI_2);
    expect_accepted(send(message(BASE_LINK_FRAME_ID, 1, 2, 3, 0)), "body east");
    EXPECT_NEAR(vehicle.velocity.x, 2, 1e-5);
    EXPECT_NEAR(vehicle.velocity.y, 1, 1e-5);
    EXPECT_NEAR(vehicle.velocity.z, -3, 1e-5);
}

TEST_F(VelocityConverter, Airspeed)
{
    // forward only: an airspeed. The yaw rate has no effect
    expect_accepted(send(message(BASE_LINK_FRAME_ID, 15, NAN, NAN, 0.5)), "airspeed");
    EXPECT_FLOAT_EQ(vehicle.airspeed, 15.0f);
    // no airspeed in the frame of the map
    expect_invalid(send(message(MAP_FRAME, 15, NAN, NAN, 0)), "airspeed in map");
    // some NaN values are not an airspeed
    expect_invalid(send(message(BASE_LINK_FRAME_ID, 15, NAN, 0, 0)), "y NaN");
    expect_invalid(send(message(BASE_LINK_FRAME_ID, 15, 0, NAN, 0)), "z NaN");
    expect_invalid(send(message(BASE_LINK_FRAME_ID, NAN, NAN, NAN, 0)), "all NaN");
    expect_invalid(send(message(BASE_LINK_FRAME_ID, INFINITY, NAN, NAN, 0)), "infinite airspeed");
    expect_invalid(send(message(BASE_LINK_FRAME_ID, 1e300, NAN, NAN, 0)), "1e300 airspeed");
}

TEST_F(VelocityConverter, BadValues)
{
    for (const char *frame_id : { MAP_FRAME, BASE_LINK_FRAME_ID }) {
        for (const double bad : BAD_VALUES) {
            expect_invalid(send(message(frame_id, bad, 0, 0, 0)), "x");
            expect_invalid(send(message(frame_id, 0, bad, 0, 0)), "y");
            expect_invalid(send(message(frame_id, 0, 0, bad, 0)), "z");
            expect_invalid(send(message(frame_id, 0, 0, 0, bad)), "yaw rate");
        }
        expect_invalid(send(message(frame_id, NAN, 0, 0, 0)), "x NaN");
        expect_invalid(send(message(frame_id, 0, NAN, 0, 0)), "y NaN");
        expect_invalid(send(message(frame_id, 0, 0, NAN, 0)), "z NaN");
    }
}

TEST_F(VelocityConverter, UnknownFrame)
{
    for (const char *frame_id : { "", "odom", "MAP", "map ", "base_link_ned", "base_lin", "WGS-84" }) {
        expect_invalid(send(message(frame_id, 1, 0, 0, 0)), frame_id);
    }
}

// a good message with no control is a state. A bad message is INVALID also then
TEST_F(VelocityConverter, NotInControl)
{
    vehicle.mode = MODE_LOITER;
    EXPECT_FALSE(send(message(MAP_FRAME, 1, 0, 0, 0)));
    EXPECT_EQ(vehicle.status().last_result, Result::NOT_READY);
    EXPECT_FALSE(send(message("odom", 1, 0, 0, 0)));
    EXPECT_EQ(vehicle.status().last_result, Result::INVALID);
    EXPECT_EQ(vehicle.status().rejected_count, 2U);
    EXPECT_EQ(vehicle.calls, 0);
}

// ---------------------------------------------------------------------------
// the global position message
// ---------------------------------------------------------------------------

class PositionConverter : public Converters
{
protected:
    // the frame numbers of REP 147
    static constexpr uint8_t ABSOLUTE = 5;
    static constexpr uint8_t ABOVE_HOME = 6;
    static constexpr uint8_t ABOVE_TERRAIN = 11;

    bool send(double latitude, double longitude, float altitude, uint8_t frame = ABOVE_HOME,
              uint16_t type_mask = 0, const char *frame_id = MAP_FRAME)
    {
        ardupilot_msgs_msg_GlobalPosition msg {};
        set_frame_id(msg.header.frame_id, frame_id);
        msg.coordinate_frame = frame;
        msg.type_mask = type_mask;
        msg.latitude = latitude;
        msg.longitude = longitude;
        msg.altitude = altitude;
        return AP_DDS_External_Control::handle_global_position_control(msg);
    }

    void expect_location(int32_t lat, int32_t lng, int32_t alt_cm, Location::AltFrame frame)
    {
        EXPECT_EQ(vehicle.location.lat, lat);
        EXPECT_EQ(vehicle.location.lng, lng);
        EXPECT_EQ(vehicle.location.alt, alt_cm);
        EXPECT_EQ(vehicle.location.get_alt_frame(), frame);
    }
};

TEST_F(PositionConverter, EachFrame)
{
    expect_accepted(send(51.5, -0.25, 120.5f, ABSOLUTE), "absolute");
    expect_location(515000000, -2500000, 12050, Location::AltFrame::ABSOLUTE);
    expect_accepted(send(-33.75, 151.125, 20.0f, ABOVE_HOME), "above home");
    expect_location(-337500000, 1511250000, 2000, Location::AltFrame::ABOVE_HOME);
    expect_accepted(send(1.5, 2.5, 30.25f, ABOVE_TERRAIN), "above terrain");
    expect_location(15000000, 25000000, 3025, Location::AltFrame::ABOVE_TERRAIN);
    // below home
    expect_accepted(send(1.5, 2.5, -3.5f, ABOVE_HOME), "below home");
    expect_location(15000000, 25000000, -350, Location::AltFrame::ABOVE_HOME);

    for (uint16_t frame = 0; frame <= UINT8_MAX; frame++) {
        if (frame != ABSOLUTE && frame != ABOVE_HOME && frame != ABOVE_TERRAIN) {
            expect_invalid(send(1.5, 2.5, 30, uint8_t(frame)), "unknown frame");
        }
    }
    expect_invalid(send(1.5, 2.5, 30, ABOVE_HOME, 0, BASE_LINK_FRAME_ID), "base_link");
    expect_invalid(send(1.5, 2.5, 30, ABOVE_HOME, 0, ""), "no frame");
}

TEST_F(PositionConverter, Range)
{
    expect_accepted(send(90, 180, 10), "the largest");
    expect_location(900000000, 1800000000, 1000, Location::AltFrame::ABOVE_HOME);
    expect_accepted(send(-90, -180, 10), "the smallest");
    expect_location(-900000000, -1800000000, 1000, Location::AltFrame::ABOVE_HOME);

    expect_invalid(send(91, 0, 10), "latitude 91");
    expect_invalid(send(-91, 0, 10), "latitude -91");
    expect_invalid(send(0, 181, 10), "longitude 181");
    expect_invalid(send(0, -181, 10), "longitude -181");
    for (const double bad : { 1e300, -1e300, double(INFINITY), -double(INFINITY), double(NAN) }) {
        expect_invalid(send(bad, 1, 10), "latitude");
        expect_invalid(send(1, bad, 10), "longitude");
    }
    for (const float bad : { 1.1e6f, -1.1e6f, 1e38f, -1e38f, INFINITY, -INFINITY, NAN }) {
        expect_invalid(send(1, 1, bad), "altitude");
    }
    // a message with no values
    expect_invalid(send(0, 0, 0), "all zero");
}

TEST_F(PositionConverter, TypeMask)
{
    // ignore the latitude, the longitude or the altitude: no target
    for (const uint16_t mask : { 1, 2, 4, 7, 0xFFFF }) {
        expect_invalid(send(1.5, 2.5, 30, ABOVE_HOME, mask), "mask");
    }
    // ignore the velocity, the acceleration and the yaw
    expect_accepted(send(1.5, 2.5, 30, ABOVE_HOME, 0xFFF8), "position only");
    expect_location(15000000, 25000000, 3000, Location::AltFrame::ABOVE_HOME);
}

// ---------------------------------------------------------------------------
// the trajectory message
// ---------------------------------------------------------------------------

class TrajectoryConverter : public Converters
{
protected:
    static constexpr uint8_t NED = 1;
    static constexpr uint8_t ENU = 2;

    // a message with nothing commanded
    static ardupilot_msgs_msg_TrajectorySetpoint message(uint8_t frame)
    {
        ardupilot_msgs_msg_TrajectorySetpoint msg {};
        msg.frame = frame;
        set_vector(msg.position, NAN, NAN, NAN);
        set_vector(msg.velocity, NAN, NAN, NAN);
        set_vector(msg.acceleration, NAN, NAN, NAN);
        msg.yaw = NAN;
        msg.yaw_rate = NAN;
        return msg;
    }

    static ardupilot_msgs_msg_TrajectorySetpoint full_message(uint8_t frame)
    {
        ardupilot_msgs_msg_TrajectorySetpoint msg = message(frame);
        set_vector(msg.position, 10, 20, 30);
        set_vector(msg.velocity, 1, 2, 3);
        set_vector(msg.acceleration, 0.25, 0.5, 0.75);
        msg.yaw = 0.25f;
        msg.yaw_rate = 0.125f;
        return msg;
    }

    static bool send(const ardupilot_msgs_msg_TrajectorySetpoint &msg)
    {
        return AP_DDS_External_Control::handle_trajectory(msg);
    }

    void expect_groups(bool position, bool velocity, bool acceleration, bool yaw, bool yaw_rate)
    {
        const auto &sp = vehicle.trajectory;
        EXPECT_EQ(sp.use_position, position);
        EXPECT_EQ(sp.use_velocity, velocity);
        EXPECT_EQ(sp.use_acceleration, acceleration);
        EXPECT_EQ(sp.use_yaw, yaw);
        EXPECT_EQ(sp.use_yaw_rate, yaw_rate);
    }
};

TEST_F(TrajectoryConverter, NedFrame)
{
    expect_accepted(send(full_message(NED)), "NED");
    expect_groups(true, true, true, true, true);
    expect_vector(vehicle.trajectory.position_ned_m.tofloat(), 10, 20, 30);
    expect_vector(vehicle.trajectory.velocity_ned_ms, 1, 2, 3);
    expect_vector(vehicle.trajectory.acceleration_ned_mss, 0.25f, 0.5f, 0.75f);
    EXPECT_FLOAT_EQ(vehicle.trajectory.yaw_rad, 0.25f);
    EXPECT_FLOAT_EQ(vehicle.trajectory.yaw_rate_rads, 0.125f);
}

TEST_F(TrajectoryConverter, EnuFrame)
{
    expect_accepted(send(full_message(ENU)), "ENU");
    expect_groups(true, true, true, true, true);
    expect_vector(vehicle.trajectory.position_ned_m.tofloat(), 20, 10, -30);
    expect_vector(vehicle.trajectory.velocity_ned_ms, 2, 1, -3);
    expect_vector(vehicle.trajectory.acceleration_ned_mss, 0.5f, 0.25f, -0.75f);
    EXPECT_NEAR(vehicle.trajectory.yaw_rad, M_PI_2 - 0.25, 1e-6);
    EXPECT_FLOAT_EQ(vehicle.trajectory.yaw_rate_rads, -0.125f);

    // yaw from the east: north is a quarter turn to the left, west is a half turn
    ardupilot_msgs_msg_TrajectorySetpoint msg = full_message(ENU);
    msg.yaw = float(M_PI_2);
    expect_accepted(send(msg), "north");
    EXPECT_NEAR(vehicle.trajectory.yaw_rad, 0, 1e-6);
    msg.yaw = float(M_PI);
    expect_accepted(send(msg), "west");
    EXPECT_NEAR(vehicle.trajectory.yaw_rad, -M_PI_2, 1e-6);
}

TEST_F(TrajectoryConverter, OneGroup)
{
    ardupilot_msgs_msg_TrajectorySetpoint msg = message(ENU);
    set_vector(msg.position, 1, 2, 3);
    expect_accepted(send(msg), "position");
    expect_groups(true, false, false, false, false);
    expect_vector(vehicle.trajectory.velocity_ned_ms, 0, 0, 0);
    EXPECT_FLOAT_EQ(vehicle.trajectory.yaw_rad, 0);

    msg = message(ENU);
    set_vector(msg.velocity, 1, 2, 3);
    msg.yaw_rate = 0.5f;
    expect_accepted(send(msg), "velocity");
    expect_groups(false, true, false, false, true);
    expect_vector(vehicle.trajectory.position_ned_m.tofloat(), 0, 0, 0);
    expect_vector(vehicle.trajectory.velocity_ned_ms, 2, 1, -3);

    msg = message(NED);
    set_vector(msg.acceleration, 1, 2, 3);
    msg.yaw = 0.5f;
    expect_accepted(send(msg), "acceleration");
    expect_groups(false, false, true, true, false);

    // nothing, or a yaw only
    expect_invalid(send(message(NED)), "nothing");
    msg = message(ENU);
    msg.yaw = 0.5f;
    msg.yaw_rate = 0.5f;
    expect_invalid(send(msg), "yaw only");
}

// 1 or 2 NaN values in a group: refused, in each frame and each group
TEST_F(TrajectoryConverter, PartialNan)
{
    for (const uint8_t frame : { NED, ENU }) {
        for (uint8_t nan_bits = 1; nan_bits < 7; nan_bits++) {
            const double x = (nan_bits & 1) != 0 ? double(NAN) : 1;
            const double y = (nan_bits & 2) != 0 ? double(NAN) : 1;
            const double z = (nan_bits & 4) != 0 ? double(NAN) : 1;
            ardupilot_msgs_msg_TrajectorySetpoint msg = full_message(frame);
            set_vector(msg.position, x, y, z);
            expect_invalid(send(msg), "position");
            msg = full_message(frame);
            set_vector(msg.velocity, x, y, z);
            expect_invalid(send(msg), "velocity");
            msg = full_message(frame);
            set_vector(msg.acceleration, x, y, z);
            expect_invalid(send(msg), "acceleration");
        }
    }
}

TEST_F(TrajectoryConverter, BadValues)
{
    for (const uint8_t frame : { NED, ENU }) {
        for (const double bad : BAD_VALUES) {
            for (uint8_t axis = 0; axis < 3; axis++) {
                const double x = axis == 0 ? bad : 1;
                const double y = axis == 1 ? bad : 1;
                const double z = axis == 2 ? bad : 1;
                ardupilot_msgs_msg_TrajectorySetpoint msg = full_message(frame);
                set_vector(msg.position, x, y, z);
                expect_invalid(send(msg), "position");
                msg = full_message(frame);
                set_vector(msg.velocity, x, y, z);
                expect_invalid(send(msg), "velocity");
                msg = full_message(frame);
                set_vector(msg.acceleration, x, y, z);
                expect_invalid(send(msg), "acceleration");
            }
        }
        for (const float bad : { INFINITY, -INFINITY, 1e38f, 2000.0f }) {
            ardupilot_msgs_msg_TrajectorySetpoint msg = full_message(frame);
            msg.yaw = bad;
            expect_invalid(send(msg), "yaw");
            msg = full_message(frame);
            msg.yaw_rate = bad;
            expect_invalid(send(msg), "yaw rate");
        }
    }
}

TEST_F(TrajectoryConverter, UnknownFrame)
{
    for (uint16_t frame = 0; frame <= UINT8_MAX; frame++) {
        if (frame != NED && frame != ENU) {
            expect_invalid(send(full_message(uint8_t(frame))), "unknown frame");
        }
    }
}

// ---------------------------------------------------------------------------
// the attitude message
// ---------------------------------------------------------------------------

class AttitudeConverter : public Converters
{
protected:
    static constexpr uint8_t NED_FRD = 1;
    static constexpr uint8_t ENU_FLU = 2;

    static ardupilot_msgs_msg_AttitudeSetpoint message(uint8_t frame, double w, double x, double y, double z)
    {
        ardupilot_msgs_msg_AttitudeSetpoint msg {};
        msg.frame = frame;
        msg.orientation.w = w;
        msg.orientation.x = x;
        msg.orientation.y = y;
        msg.orientation.z = z;
        msg.use_thrust = true;
        msg.thrust = 0.5f;
        return msg;
    }

    static bool send(const ardupilot_msgs_msg_AttitudeSetpoint &msg)
    {
        return AP_DDS_External_Control::handle_attitude(msg);
    }

    void expect_euler(float roll, float pitch, float yaw)
    {
        float r, p, y;
        vehicle.attitude.attitude.to_euler(r, p, y);
        EXPECT_NEAR(r, roll, 1e-5);
        EXPECT_NEAR(p, pitch, 1e-5);
        EXPECT_NEAR(y, yaw, 1e-5);
    }
};

TEST_F(AttitudeConverter, NedFrame)
{
    expect_accepted(send(message(NED_FRD, 1, 0, 0, 0)), "level to the north");
    expect_euler(0, 0, 0);
    expect_accepted(send(message(NED_FRD, cos(0.1), sin(0.1), 0, 0)), "roll");
    expect_euler(0.2f, 0, 0);
    expect_accepted(send(message(NED_FRD, cos(0.1), 0, sin(0.1), 0)), "pitch");
    expect_euler(0, 0.2f, 0);
    expect_accepted(send(message(NED_FRD, cos(0.1), 0, 0, sin(0.1))), "yaw");
    expect_euler(0, 0, 0.2f);
}

TEST_F(AttitudeConverter, EnuFrame)
{
    // level, to the east
    expect_accepted(send(message(ENU_FLU, 1, 0, 0, 0)), "level to the east");
    expect_euler(0, 0, float(M_PI_2));
    // the left side up: a roll to the right
    expect_accepted(send(message(ENU_FLU, cos(0.1), sin(0.1), 0, 0)), "roll");
    expect_euler(0.2f, 0, float(M_PI_2));
    // a turn about the left axis: the nose goes down
    expect_accepted(send(message(ENU_FLU, cos(0.1), 0, sin(0.1), 0)), "pitch");
    expect_euler(0, -0.2f, float(M_PI_2));
    // a turn to the left
    expect_accepted(send(message(ENU_FLU, cos(0.1), 0, 0, sin(0.1))), "yaw");
    expect_euler(0, 0, float(M_PI_2) - 0.2f);
}

TEST_F(AttitudeConverter, RatesAndThrust)
{
    ardupilot_msgs_msg_AttitudeSetpoint msg = message(NED_FRD, NAN, NAN, NAN, NAN);
    // with body rates the orientation has no effect
    msg.use_body_rates = true;
    set_vector(msg.body_rates, 0.125, 0.25, 0.5);
    expect_accepted(send(msg), "FRD rates");
    EXPECT_TRUE(vehicle.attitude.use_body_rates);
    expect_vector(vehicle.attitude.body_rates_rads, 0.125f, 0.25f, 0.5f);
    EXPECT_TRUE(vehicle.attitude.use_thrust);
    EXPECT_FLOAT_EQ(vehicle.attitude.thrust, 0.5f);

    msg.frame = ENU_FLU;
    expect_accepted(send(msg), "FLU rates");
    expect_vector(vehicle.attitude.body_rates_rads, 0.125f, -0.25f, -0.5f);

    // the climb rate is positive up in each frame
    msg.use_thrust = false;
    msg.climb_rate = 1.5f;
    expect_accepted(send(msg), "climb rate");
    EXPECT_FALSE(vehicle.attitude.use_thrust);
    EXPECT_FLOAT_EQ(vehicle.attitude.climb_rate_ms, 1.5f);
    EXPECT_FLOAT_EQ(vehicle.attitude.thrust, 0.0f);
}

TEST_F(AttitudeConverter, BadValues)
{
    for (const uint8_t frame : { NED_FRD, ENU_FLU }) {
        // a value that is not finite or too large, in each field
        for (uint8_t i = 0; i < ARRAY_SIZE(BAD_VALUES) + 1; i++) {
            const double bad = i < ARRAY_SIZE(BAD_VALUES) ? BAD_VALUES[i] : double(NAN);
            expect_invalid(send(message(frame, bad, 0, 0, 0)), "w");
            expect_invalid(send(message(frame, 1, bad, 0, 0)), "x");
            expect_invalid(send(message(frame, 1, 0, bad, 0)), "y");
            expect_invalid(send(message(frame, 1, 0, 0, bad)), "z");
            for (uint8_t axis = 0; axis < 3; axis++) {
                ardupilot_msgs_msg_AttitudeSetpoint msg = message(frame, 1, 0, 0, 0);
                msg.use_body_rates = true;
                set_vector(msg.body_rates, axis == 0 ? bad : 0, axis == 1 ? bad : 0, axis == 2 ? bad : 0);
                expect_invalid(send(msg), "body rate");
            }
        }
        // not a rotation
        expect_invalid(send(message(frame, 0, 0, 0, 0)), "zero length");
        expect_invalid(send(message(frame, 0.5, 0, 0, 0)), "half length");
        expect_invalid(send(message(frame, 2, 0, 0, 0)), "double length");

        ardupilot_msgs_msg_AttitudeSetpoint msg = message(frame, 1, 0, 0, 0);
        for (const float bad : { -0.1f, 1.1f, INFINITY, -INFINITY, NAN }) {
            msg.thrust = bad;
            expect_invalid(send(msg), "thrust");
        }
        msg.use_thrust = false;
        for (const float bad : { 2000.0f, -2000.0f, INFINITY, -INFINITY, NAN }) {
            msg.climb_rate = bad;
            expect_invalid(send(msg), "climb rate");
        }
    }
}

TEST_F(AttitudeConverter, UnknownFrame)
{
    for (uint16_t frame = 0; frame <= UINT8_MAX; frame++) {
        if (frame != NED_FRD && frame != ENU_FLU) {
            expect_invalid(send(message(uint8_t(frame), 1, 0, 0, 0)), "unknown frame");
        }
    }
}

// the companion never arms (S-125)
TEST_F(Converters, ArmIsDenied)
{
    EXPECT_FALSE(AP_DDS_External_Control::arm());
    EXPECT_EQ(vehicle.status().last_result, Result::DENIED);
    EXPECT_EQ(vehicle.status().rejected_count, 1U);
}

#endif // AP_DDS_ENABLED && AP_DDS_COMPANION_CONTROL_ENABLED

AP_GTEST_MAIN()
