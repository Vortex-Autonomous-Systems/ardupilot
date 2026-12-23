/*
  A change of FENCE_TYPE while the vehicle operates: which fences become
  active. The class Fence below does the same steps as AC_Fence::update()
  and AC_Fence::enable().
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_Fence/AC_Fence_TypeChange.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static const uint8_t ALT_MAX = 1;
static const uint8_t CIRCLE = 2;
static const uint8_t POLYGON = 4;
static const uint8_t FLOOR = 8;
static const uint8_t NOT_FLOOR = 7;
static const uint8_t ALL = 15;

class Fence
{
public:
    // the constructor of AC_Fence: FENCE_TYPE has its default
    explicit Fence(uint8_t default_type) : type(default_type)
    {
        rules.reset(false, type);
    }

    // FENCE_ENABLE changes, or it is 1 at the first update
    void set_enable(bool value)
    {
        enable_param = value;
        active = value ? (type & NOT_FLOOR) : 0;
        rules.reset(value, type);
    }

    // FENCE_AUTOENABLE changes, and FENCE_ENABLE does not
    void write_auto_enable()
    {
        if (rules.auto_enable_applies(enable_param)) {
            set_enable(enable_param);
        } else {
            update();
        }
    }

    void enable(bool value, uint8_t mask, bool by_person)
    {
        const uint8_t before = active;
        const uint8_t fences = type & mask;
        active = value ? (before | fences) : (before & ~fences);
        rules.command(value, mask, type, before, by_person);
    }

    void person(bool value, uint8_t mask) { enable(value, mask, true); }
    void automatic(bool value, uint8_t mask) { enable(value, mask, false); }

    // returns the types that become active
    uint8_t update()
    {
        const uint8_t before = active;
        const uint8_t added = rules.update(type, refused);
        if (added != 0) {
            enable(true, added, false);
        }
        const uint8_t now_active = active & ~before;
        active &= rules.can_be_active(type);
        return now_active;
    }

    // a station writes FENCE_TYPE, and the update sees it
    uint8_t write(uint8_t new_type)
    {
        type = new_type;
        return update();
    }

    AC_Fence_TypeChange rules;
    uint8_t type;
    uint8_t active = 0;
    bool refused = false;
    bool enable_param = false;
};

static Fence fence_on(uint8_t type)
{
    Fence f(type);
    f.set_enable(true);
    return f;
}

TEST(FenceTypeChange, AnAddedTypeBecomesActive)
{
    Fence f = fence_on(POLYGON);
    EXPECT_EQ(0, f.update());
    EXPECT_EQ(ALT_MAX | CIRCLE, f.write(ALT_MAX | CIRCLE | POLYGON));
    EXPECT_EQ(ALT_MAX | CIRCLE | POLYGON, f.active);
    EXPECT_FALSE(f.refused);
    // one time only
    EXPECT_EQ(0, f.update());
}

TEST(FenceTypeChange, TheFloorKeepsItsOwnLogic)
{
    Fence f = fence_on(CIRCLE);
    EXPECT_EQ(0, f.write(CIRCLE | FLOOR));
    EXPECT_EQ(CIRCLE, f.active);
    EXPECT_FALSE(f.refused);
    EXPECT_FALSE(f.rules.floor_stays_off());
    EXPECT_EQ(ALT_MAX, f.write(CIRCLE | FLOOR | ALT_MAX));

    // an active floor stays active, and a removed floor does not come back
    f.automatic(true, FLOOR);
    EXPECT_EQ(0, f.write(FLOOR | ALT_MAX));
    EXPECT_EQ(FLOOR | ALT_MAX, f.active);
    EXPECT_EQ(0, f.write(ALT_MAX));
    EXPECT_EQ(0, f.write(FLOOR | ALT_MAX));
    EXPECT_EQ(ALT_MAX, f.active);
}

TEST(FenceTypeChange, ARemovedTypeComesBack)
{
    Fence f = fence_on(ALT_MAX | CIRCLE);
    EXPECT_EQ(0, f.write(CIRCLE));
    EXPECT_EQ(CIRCLE, f.active);
    EXPECT_EQ(ALT_MAX, f.write(ALT_MAX | CIRCLE));
    // all types change at the same time
    EXPECT_EQ(POLYGON, f.write(POLYGON));
    EXPECT_EQ(POLYGON, f.active);
}

TEST(FenceTypeChange, NoTypeBeforeTheChange)
{
    // FENCE_ENABLE is 1, but nothing could be active
    for (const uint8_t type : { uint8_t(0), FLOOR }) {
        SCOPED_TRACE(type);
        Fence f = fence_on(type);
        EXPECT_EQ(0, f.update());
        EXPECT_EQ(0, f.active);
        EXPECT_EQ(ALT_MAX | CIRCLE, f.write(type | ALT_MAX | CIRCLE));
        EXPECT_FALSE(f.refused);
    }
    // and a type of 0 in the time between
    Fence f = fence_on(ALT_MAX | CIRCLE);
    EXPECT_EQ(0, f.write(0));
    EXPECT_EQ(0, f.active);
    EXPECT_EQ(CIRCLE, f.write(CIRCLE));
}

TEST(FenceTypeChange, OffStaysOff)
{
    // a person (command or RC switch), or an automatic function (landing,
    // disarm)
    for (const bool by_person : { true, false }) {
        SCOPED_TRACE(by_person);
        Fence f = fence_on(CIRCLE);
        f.enable(false, ALL, by_person);
        EXPECT_EQ(0, f.write(ALT_MAX | CIRCLE));
        EXPECT_EQ(0, f.active);
        EXPECT_TRUE(f.refused);
        // the warning comes one time only
        EXPECT_EQ(0, f.update());
        EXPECT_FALSE(f.refused);

        // on again: a later change acts
        f.enable(true, ALL, by_person);
        EXPECT_EQ(ALT_MAX | CIRCLE, f.active);
        EXPECT_EQ(POLYGON, f.write(ALT_MAX | CIRCLE | POLYGON));
    }
}

TEST(FenceTypeChange, OffStaysOffThroughTypeZero)
{
    for (const uint8_t between : { uint8_t(0), FLOOR }) {
        SCOPED_TRACE(between);
        Fence f = fence_on(NOT_FLOOR);
        f.person(false, ALL);
        EXPECT_EQ(0, f.write(between));
        EXPECT_FALSE(f.refused);
        EXPECT_EQ(0, f.write(NOT_FLOOR));
        EXPECT_EQ(0, f.active);
        EXPECT_TRUE(f.refused);
    }
    // the command comes while the type is 0
    Fence f = fence_on(NOT_FLOOR);
    EXPECT_EQ(0, f.write(0));
    f.person(false, ALL);
    EXPECT_EQ(0, f.write(NOT_FLOOR));
    EXPECT_EQ(0, f.active);
}

TEST(FenceTypeChange, OffByMasksOneAfterTheOther)
{
    Fence f = fence_on(ALT_MAX | CIRCLE);
    f.person(false, ALT_MAX);
    f.person(false, CIRCLE);
    EXPECT_EQ(0, f.write(NOT_FLOOR));
    EXPECT_EQ(0, f.active);

    // the last active fence is the floor
    Fence g = fence_on(ALT_MAX | FLOOR);
    g.automatic(true, FLOOR);
    g.person(false, ALT_MAX);
    g.person(false, FLOOR);
    EXPECT_EQ(0, g.write(ALT_MAX | FLOOR | CIRCLE));
    EXPECT_EQ(0, g.active);

    // the mask has all fences but not the floor, and the floor stays active
    Fence h = fence_on(ALT_MAX | FLOOR);
    h.automatic(true, FLOOR);
    h.person(false, NOT_FLOOR);
    EXPECT_EQ(0, h.write(ALT_MAX | FLOOR | CIRCLE));
    EXPECT_EQ(FLOOR, h.active);
}

TEST(FenceTypeChange, ADisabledTypeStaysOff)
{
    Fence f = fence_on(ALT_MAX | CIRCLE);
    f.person(false, ALT_MAX);
    EXPECT_EQ(POLYGON, f.write(NOT_FLOOR));
    EXPECT_EQ(CIRCLE | POLYGON, f.active);

    // the active floor keeps the fence on
    Fence g = fence_on(ALT_MAX | FLOOR);
    g.automatic(true, FLOOR);
    g.person(false, ALT_MAX);
    EXPECT_EQ(CIRCLE, g.write(ALT_MAX | FLOOR | CIRCLE));
    EXPECT_EQ(FLOOR | CIRCLE, g.active);
}

TEST(FenceTypeChange, ACommandForTheFloorOnly)
{
    // it does not switch the other fences off. The automatic function sends
    // it again and again on the ground
    for (const bool by_person : { true, false }) {
        SCOPED_TRACE(by_person);
        Fence f = fence_on(FLOOR);
        f.enable(false, FLOOR, by_person);
        EXPECT_EQ(CIRCLE, f.write(FLOOR | CIRCLE));
    }
    // the landing stops the floor, which was the last active fence
    Fence a = fence_on(ALT_MAX | FLOOR);
    a.automatic(true, FLOOR);
    a.person(false, ALT_MAX);
    a.automatic(false, FLOOR);
    EXPECT_EQ(0, a.active);
    EXPECT_EQ(CIRCLE, a.write(ALT_MAX | FLOOR | CIRCLE));

    // it does not switch the other fences on
    Fence f = fence_on(ALT_MAX | FLOOR);
    f.person(false, ALL);
    f.person(true, FLOOR);
    EXPECT_EQ(FLOOR, f.active);
    EXPECT_EQ(0, f.write(ALT_MAX | FLOOR | CIRCLE));
    EXPECT_EQ(FLOOR, f.active);
}

TEST(FenceTypeChange, ACommandBeforeTheUpdate)
{
    // the station writes the type, and then sends the command at once
    Fence f = fence_on(CIRCLE);
    f.type = ALT_MAX | CIRCLE;
    f.person(false, ALT_MAX);
    EXPECT_EQ(0, f.update());
    EXPECT_EQ(CIRCLE, f.active);

    // the type came while the fence was off. Then a person switches on one
    // type only
    Fence g(POLYGON);
    g.type = NOT_FLOOR;
    g.person(true, CIRCLE);
    EXPECT_EQ(0, g.update());
    EXPECT_EQ(CIRCLE, g.active);

    // a removed type, a command, and the type again
    Fence h = fence_on(NOT_FLOOR);
    h.type = CIRCLE;
    h.person(false, ALL);
    h.type = NOT_FLOOR;
    EXPECT_EQ(0, h.update());
    EXPECT_EQ(0, h.active);
}

TEST(FenceTypeChange, TheFloorAfterOff)
{
    // the floor type comes after the fence was switched off: the automatic
    // start of the floor must wait
    Fence f = fence_on(CIRCLE);
    f.person(false, ALL);
    EXPECT_TRUE(f.rules.floor_stays_off());
    EXPECT_EQ(0, f.write(CIRCLE | FLOOR));
    EXPECT_FALSE(f.refused);
    EXPECT_TRUE(f.rules.floor_stays_off());
    // it ends with the next command, and with FENCE_ENABLE
    Fence g = f;
    g.person(true, ALL);
    EXPECT_FALSE(g.rules.floor_stays_off());
    g = f;
    g.person(true, FLOOR);
    EXPECT_FALSE(g.rules.floor_stays_off());
    g = f;
    g.set_enable(true);
    EXPECT_FALSE(g.rules.floor_stays_off());

    // with the floor in the type, the state _min_alt_state gives the rule
    Fence h = fence_on(CIRCLE | FLOOR);
    h.person(false, ALL);
    EXPECT_FALSE(h.rules.floor_stays_off());
}

TEST(FenceTypeChange, TheBootIsNotAChange)
{
    // the default is 4, and the storage has 7. FENCE_ENABLE is 0
    Fence f(POLYGON);
    EXPECT_EQ(0, f.write(NOT_FLOOR));
    EXPECT_EQ(0, f.active);

    // FENCE_ENABLE is 1: AC_Fence::update() applies the type as a whole
    Fence g(POLYGON);
    g.type = NOT_FLOOR;
    g.set_enable(true);
    EXPECT_EQ(NOT_FLOOR, g.active);
    EXPECT_EQ(0, g.update());

    // the RC switch is on before the first update
    Fence h(POLYGON);
    h.type = ALL;
    h.person(true, ALL);
    EXPECT_EQ(0, h.update());
    EXPECT_EQ(ALL, h.active);
}

TEST(FenceTypeChange, EnableSetsTheState)
{
    Fence f = fence_on(CIRCLE);
    f.set_enable(false);
    EXPECT_EQ(0, f.write(ALT_MAX | CIRCLE));
    EXPECT_EQ(0, f.active);
    f.person(false, ALL);
    f.set_enable(true);
    EXPECT_EQ(POLYGON, f.write(NOT_FLOOR));
}

TEST(FenceTypeChange, EnableAndTypeAtTheSameTime)
{
    // FENCE_ENABLE applies the new type as a whole. A type that it did not
    // have is new at the next update
    Fence f = fence_on(NOT_FLOOR);
    f.set_enable(false);
    f.type = POLYGON;
    f.set_enable(true);
    EXPECT_EQ(POLYGON, f.active);
    EXPECT_EQ(ALT_MAX | CIRCLE, f.write(NOT_FLOOR));
}

TEST(FenceTypeChange, AutoEnableDoesNotStartAFenceThatAPersonSwitchedOff)
{
    Fence f = fence_on(ALT_MAX | CIRCLE);
    f.person(false, ALL);
    f.write_auto_enable();
    EXPECT_EQ(0, f.active);
    EXPECT_FALSE(f.rules.is_on());
    // the disarm or the landing after it does not change this
    f.automatic(false, ALL);
    f.write_auto_enable();
    EXPECT_EQ(0, f.active);
    // FENCE_ENABLE 0 and then 1 is a clear command
    f.set_enable(false);
    f.set_enable(true);
    EXPECT_EQ(ALT_MAX | CIRCLE, f.active);

    // a person switches the fence off after the disarm
    Fence g = fence_on(CIRCLE);
    g.automatic(false, ALL);
    g.person(false, ALL);
    g.write_auto_enable();
    EXPECT_EQ(0, g.active);

    // a person disabled one type
    Fence h = fence_on(ALT_MAX | CIRCLE);
    h.person(false, ALT_MAX);
    h.write_auto_enable();
    EXPECT_EQ(CIRCLE, h.active);
    EXPECT_TRUE(h.rules.is_on());
}

TEST(FenceTypeChange, AutoEnableOnTheGround)
{
    // the fence is on: it stays on
    Fence f = fence_on(ALT_MAX | CIRCLE);
    f.write_auto_enable();
    EXPECT_EQ(ALT_MAX | CIRCLE, f.active);

    // the disarm switched the fence off. Without the start here, the next
    // flight has no fence with FENCE_AUTOENABLE 0
    f.automatic(false, ALL);
    f.write_auto_enable();
    EXPECT_EQ(ALT_MAX | CIRCLE, f.active);
    // also if a person switched it off and on before
    f.person(false, ALL);
    f.person(true, ALL);
    f.automatic(false, ALL);
    f.write_auto_enable();
    EXPECT_EQ(ALT_MAX | CIRCLE, f.active);
    // FENCE_ENABLE ends the "off" of a person
    f.person(false, ALL);
    f.set_enable(false);
    f.set_enable(true);
    f.automatic(false, ALL);
    f.write_auto_enable();
    EXPECT_EQ(ALT_MAX | CIRCLE, f.active);

    // FENCE_ENABLE is 0: the change stops a fence that a command started
    Fence g(CIRCLE);
    g.person(true, ALL);
    g.write_auto_enable();
    EXPECT_EQ(0, g.active);
}

AP_GTEST_MAIN()
