/*
  The ground-contact relax of the horizontal controller (F-20).
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_AttitudeControl/AC_GroundContactRelax.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static constexpr float DT = 0.0025f;    // 400 Hz
static constexpr float VEL_P = 2.0f;

TEST(GroundContactRelax, NoContactGivesTheUpstreamDemand)
{
    AC_GroundContactRelax r;
    for (uint32_t i = 0; i < 4000; i++) {
        r.update(false, DT);
        ASSERT_FALSE(r.active());
        ASSERT_EQ(1.0f, r.get_scale());
        const Vector2f accel{float(i % 50) * 0.2f, -3.0f};
        const Vector2f vel{5.0f, -7.0f};
        const Vector2f out = r.demand(accel, vel, VEL_P);
        // bit by bit the same
        ASSERT_EQ(accel.x, out.x);
        ASSERT_EQ(accel.y, out.y);
    }
}

TEST(GroundContactRelax, OneToZeroToOneWithNoStep)
{
    const float a_max = 5.66f;  // 30 degrees of lean
    const Vector2f accel{a_max, 0.0f};
    const Vector2f vel{3.0f, 4.0f};
    // one step of the scale changes the demand by not more than the
    // difference between the two demands
    const float range = a_max + 1.7f;
    const float limit = AC_GroundContactRelax::alpha(DT) * range + 1.0e-4f;

    AC_GroundContactRelax r;
    Vector2f last = r.demand(accel, vel, VEL_P);
    float last_scale = r.get_scale();

    for (uint32_t i = 0; i < 2000; i++) {   // 5 s of contact
        r.update(true, DT);
        const Vector2f out = r.demand(accel, vel, VEL_P);
        ASSERT_LT((out - last).length(), limit) << i;
        ASSERT_LT(r.get_scale(), last_scale) << i;
        ASSERT_GE(r.get_scale(), 0.0f);
        last = out;
        last_scale = r.get_scale();
    }
    EXPECT_LT(last_scale, 0.001f);

    uint32_t steps = 0;
    while (r.active()) {
        r.update(false, DT);
        const Vector2f out = r.demand(accel, vel, VEL_P);
        // the last step goes from 0.99 to 1
        const float step_limit = r.active() ? limit : limit + 0.01f * range;
        ASSERT_LT((out - last).length(), step_limit) << steps;
        ASSERT_GT(r.get_scale(), last_scale) << steps;
        ASSERT_LE(r.get_scale(), 1.0f);
        last = out;
        last_scale = r.get_scale();
        steps++;
        ASSERT_LT(steps, 4000U);
    }
    EXPECT_EQ(1.0f, r.get_scale());
    EXPECT_EQ(accel.x, last.x);
    EXPECT_EQ(accel.y, last.y);
}

TEST(GroundContactRelax, TheTimeConstant)
{
    // after 0.5 s the scale is about 1/e
    AC_GroundContactRelax r;
    for (uint32_t i = 0; i < 200; i++) {
        r.update(true, DT);
    }
    EXPECT_NEAR(0.368f, r.get_scale(), 0.01f);
}

TEST(GroundContactRelax, AShortContactAndBack)
{
    // a contact that starts and ends often keeps the scale in its range
    AC_GroundContactRelax r;
    for (uint32_t i = 0; i < 10000; i++) {
        r.update((i / 37) % 2 == 0, DT);
        ASSERT_GE(r.get_scale(), 0.0f);
        ASSERT_LE(r.get_scale(), 1.0f);
    }
}

TEST(GroundContactRelax, TheDampingHasALimit)
{
    AC_GroundContactRelax r;
    for (uint32_t i = 0; i < 8000; i++) {
        r.update(true, DT);
    }
    // a full relax: only the damping stays, and it is against the velocity
    for (float speed = 0.0f; speed < 50.0f; speed += 0.5f) {
        const Vector2f vel{speed * 0.6f, speed * -0.8f};
        const Vector2f out = r.demand(Vector2f{10.0f, 10.0f}, vel, VEL_P);
        const float want = MIN(speed * VEL_P, 1.7f);
        EXPECT_NEAR(want, out.length(), 0.001f) << speed;
        EXPECT_NEAR(-0.6f * want, out.x, 0.001f) << speed;
        EXPECT_NEAR(0.8f * want, out.y, 0.001f) << speed;
    }
}

TEST(GroundContactRelax, OnTheGroundTheDemandGoesToZero)
{
    AC_GroundContactRelax r;
    for (uint32_t i = 0; i < 2000; i++) {
        r.update(true, DT);
    }
    const Vector2f out = r.demand(Vector2f{5.66f, -5.66f}, Vector2f{}, VEL_P);
    EXPECT_LT(out.length(), 0.01f);
}

TEST(GroundContactRelax, NoTimeStepNoChange)
{
    EXPECT_EQ(0.0f, AC_GroundContactRelax::alpha(0.0f));
    EXPECT_EQ(0.0f, AC_GroundContactRelax::alpha(-1.0f));

    AC_GroundContactRelax r;
    r.update(true, 0.0f);
    EXPECT_EQ(1.0f, r.get_scale());
    EXPECT_FALSE(r.active());

    r.update(true, DT);
    const float scale = r.get_scale();
    EXPECT_LT(scale, 1.0f);
    r.update(true, 0.0f);
    EXPECT_EQ(scale, r.get_scale());
}

TEST(GroundContactRelax, Reset)
{
    AC_GroundContactRelax r;
    r.update(true, DT);
    EXPECT_TRUE(r.active());
    r.reset();
    EXPECT_FALSE(r.active());
}

AP_GTEST_MAIN()
