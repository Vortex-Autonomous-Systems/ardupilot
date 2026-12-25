/*
  Does a payload place stand on the ground while it waits for its release?
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Gripper/AP_Gripper_PlaceGround.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static constexpr uint32_t DT_MS = 10;

// a vehicle at the start of its release
class Vehicle {
public:
    AP_Gripper_PlaceGround ground;
    AP_Gripper_PlaceGround::Input in {};

    explicit Vehicle(uint32_t start_ms = 1000)
    {
        in.now_ms = start_ms;
        in.height_m = 20.0f;
        ground.start(in.now_ms, in.height_m);
    }

    // speed_ms: the descent speed
    void run(uint32_t time_ms, float speed_ms = 0.0f)
    {
        for (uint32_t t = 0; t < time_ms; t += DT_MS) {
            in.now_ms += DT_MS;
            in.height_m -= speed_ms * float(DT_MS) * 0.001f;
            ground.update(in);
        }
    }

    // the land detector sees the ground
    void touch()
    {
        in.ground_signs = true;
        run(DT_MS);
        in.ground_signs = false;
    }
};

TEST(PlaceGround, NoReleaseNoGround)
{
    AP_Gripper_PlaceGround ground;
    AP_Gripper_PlaceGround::Input in {};
    in.ground_signs = true;
    ground.update(in);
    EXPECT_FALSE(ground.looks());
    EXPECT_FALSE(ground.stands());
}

TEST(PlaceGround, TheSignsOfTheLandDetectorShowTheGround)
{
    Vehicle v;
    EXPECT_TRUE(v.ground.looks());
    EXPECT_FALSE(v.ground.stands());
    v.run(1000);
    EXPECT_TRUE(v.ground.looks());
    v.touch();
    EXPECT_TRUE(v.ground.stands());
    // the descent ends
    EXPECT_FALSE(v.ground.looks());
    // the signs end with the descent. The vehicle stands for the full wait
    v.run(120000);
    EXPECT_TRUE(v.ground.stands());
}

TEST(PlaceGround, TheTimeAloneIsNoGround)
{
    // also over the end of the millisecond counter
    for (const uint32_t start_ms : {0U, 1000U, UINT32_MAX - 1500U}) {
        SCOPED_TRACE(start_ms);
        Vehicle v(start_ms);
        v.run(2990);
        EXPECT_TRUE(v.ground.looks());
        v.run(DT_MS);
        EXPECT_FALSE(v.ground.looks());
        EXPECT_FALSE(v.ground.stands());
        // later signs have no descent demand: an updraft can give them
        v.touch();
        EXPECT_FALSE(v.ground.stands());
    }
}

TEST(PlaceGround, AVehicleThatGoesDownIsInTheAir)
{
    // a load on a line is on the ground, and the vehicle is above it
    Vehicle v;
    v.run(380, 0.5f);
    EXPECT_TRUE(v.ground.looks());
    v.run(40, 0.5f);
    EXPECT_FALSE(v.ground.looks());
    EXPECT_FALSE(v.ground.stands());
    v.touch();
    EXPECT_FALSE(v.ground.stands());
}

TEST(PlaceGround, AVehicleThatGoesUpStillLooks)
{
    // the thrust is too high for a moment when the load comes to the ground
    Vehicle v;
    v.run(1000, -0.5f);
    EXPECT_TRUE(v.ground.looks());
    v.touch();
    EXPECT_TRUE(v.ground.stands());
}

TEST(PlaceGround, TheErrorOfTheHeightDoesNotMoveAVehicleThatStands)
{
    Vehicle v;
    v.touch();
    v.run(10000, 0.1f);
    EXPECT_TRUE(v.ground.stands());
    v.run(20000, -0.1f);
    EXPECT_TRUE(v.ground.stands());
}

TEST(PlaceGround, AThrustThatCanLiftTheVehicleEndsIt)
{
    Vehicle v;
    v.touch();
    v.in.takeoff_thrust = true;
    v.run(DT_MS);
    EXPECT_FALSE(v.ground.stands());
    // it does not come back: the vehicle can be in the air
    v.in.takeoff_thrust = false;
    v.touch();
    EXPECT_FALSE(v.ground.stands());
    EXPECT_FALSE(v.ground.looks());
}

TEST(PlaceGround, AHorizontalMovementEndsIt)
{
    Vehicle v;
    v.touch();
    // the drift of a position estimate
    v.in.speed_ne_ms = 0.45f;
    v.run(5000);
    EXPECT_TRUE(v.ground.stands());
    v.in.speed_ne_ms = 0.55f;
    v.run(DT_MS);
    EXPECT_FALSE(v.ground.stands());
}

TEST(PlaceGround, TheClimbEndsIt)
{
    Vehicle v;
    v.touch();
    v.ground.stop();
    EXPECT_FALSE(v.ground.stands());
    EXPECT_FALSE(v.ground.looks());

    Vehicle looks;
    looks.ground.stop();
    EXPECT_FALSE(looks.ground.looks());
}

AP_GTEST_MAIN()
