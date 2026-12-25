/*
  Vortex O4: the values of a LANDING_TARGET message. The message gate of the
  companion and the MAVLink backend use this rule. The numbers are here as
  values, and not as names of the header.
 */
#include <AP_gtest.h>

#include <fenv.h>
#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <AC_PrecLand/AC_PrecLand_Message.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

GCS_Dummy _gcs;

static const float not_finite[] = { NAN, INFINITY, -INFINITY };

static mavlink_landing_target_t position()
{
    mavlink_landing_target_t packet {};
    packet.position_valid = 1;
    packet.x = 1;
    packet.y = -2;
    packet.z = 10;
    packet.distance = 10.25f;
    return packet;
}

static mavlink_landing_target_t direction()
{
    mavlink_landing_target_t packet {};
    packet.angle_x = 0.1f;
    packet.angle_y = -0.2f;
    return packet;
}

static bool valid(const mavlink_landing_target_t &packet)
{
    return AC_PrecLand_Message::values_valid(packet);
}

TEST(LandingTargetMessage, Position)
{
    EXPECT_TRUE(valid(position()));
    for (const float bad : not_finite) {
        mavlink_landing_target_t packet = position();
        packet.x = bad;
        EXPECT_FALSE(valid(packet));
        packet = position();
        packet.y = bad;
        EXPECT_FALSE(valid(packet));
        packet = position();
        packet.z = bad;
        EXPECT_FALSE(valid(packet));
        packet = position();
        packet.distance = bad;
        EXPECT_FALSE(valid(packet));
        // a position does not use the angles
        packet = position();
        packet.angle_x = bad;
        packet.angle_y = bad;
        EXPECT_TRUE(valid(packet));
    }
}

TEST(LandingTargetMessage, PositionLimits)
{
    for (const float sign : { 1.0f, -1.0f }) {
        mavlink_landing_target_t packet = position();
        packet.x = sign * 100;
        packet.y = sign * 100;
        packet.z = sign * 100;
        EXPECT_TRUE(valid(packet));
        packet.x = sign * 101;
        EXPECT_FALSE(valid(packet));
        packet.x = 0;
        packet.y = sign * 101;
        EXPECT_FALSE(valid(packet));
        packet.y = 0;
        packet.z = sign * 101;
        EXPECT_FALSE(valid(packet));
    }
    mavlink_landing_target_t packet = position();
    packet.distance = 100;
    EXPECT_TRUE(valid(packet));
    packet.distance = 101;
    EXPECT_FALSE(valid(packet));
    // the backend divides by the distance
    packet.distance = 0.011f;
    EXPECT_TRUE(valid(packet));
    for (const float distance : { 0.009f, 0.0f, -0.0f, -10.0f, 1.0e-30f }) {
        packet.distance = distance;
        EXPECT_FALSE(valid(packet)) << distance;
    }
}

TEST(LandingTargetMessage, Direction)
{
    // the distance 0: not known
    EXPECT_TRUE(valid(direction()));
    mavlink_landing_target_t packet = direction();
    packet.distance = 8;
    EXPECT_TRUE(valid(packet));
    packet.distance = 101;
    EXPECT_FALSE(valid(packet));
    packet.distance = -1;
    EXPECT_FALSE(valid(packet));
    for (const float bad : not_finite) {
        packet = direction();
        packet.angle_x = bad;
        EXPECT_FALSE(valid(packet));
        packet = direction();
        packet.angle_y = bad;
        EXPECT_FALSE(valid(packet));
        packet = direction();
        packet.distance = bad;
        EXPECT_FALSE(valid(packet));
        // a direction does not use the position
        packet = direction();
        packet.x = bad;
        EXPECT_TRUE(valid(packet));
    }
    // at 90 degrees the tangent changes its sign: the target would be on the
    // other side of the vehicle
    for (const float angle : { 1.40f, 1.571f, 2.0f, 3.2f, 100.0f }) {
        for (const float sign : { 1.0f, -1.0f }) {
            packet = direction();
            packet.angle_x = sign * angle;
            EXPECT_FALSE(valid(packet)) << sign * angle;
            packet = direction();
            packet.angle_y = sign * angle;
            EXPECT_FALSE(valid(packet)) << sign * angle;
        }
    }
    packet = direction();
    packet.angle_x = 1.39f;
    packet.angle_y = -1.39f;
    EXPECT_TRUE(valid(packet));
}

// the first SITL flight with a value that is not a number stopped here: a
// comparison of such a value is a floating point exception
TEST(LandingTargetMessage, NoFloatingPointException)
{
    for (const float bad : not_finite) {
        for (uint8_t i = 0; i < 4; i++) {
            mavlink_landing_target_t packets[] = { position(), direction() };
            for (mavlink_landing_target_t &packet : packets) {
                switch (i) {
                case 0:
                    packet.x = bad;
                    packet.angle_x = bad;
                    break;
                case 1:
                    packet.y = bad;
                    packet.angle_y = bad;
                    break;
                case 2:
                    packet.z = bad;
                    packet.angle_x = bad;
                    break;
                default:
                    packet.distance = bad;
                    break;
                }
                feclearexcept(FE_INVALID);
                // volatile: the compiler must not move the calculation behind the next call
                volatile bool result = valid(packet);
                EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad << ", value " << unsigned(i);
                EXPECT_FALSE(result);
            }
        }
    }
}

TEST(LandingTargetMessage, PositionValidHasTwoValues)
{
    mavlink_landing_target_t packet = position();
    for (uint16_t value = 0; value <= UINT8_MAX; value++) {
        packet.position_valid = value;
        EXPECT_EQ(valid(packet), value <= 1) << value;
    }
}

AP_GTEST_MAIN()
