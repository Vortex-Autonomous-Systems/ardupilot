/*
  Vortex CR-0022: the class of each mode reason, the priority of the failsafes
  and the bits of VX_MODE and VX_FSAFE. The numbers are the contract with the
  station and the companion (autopilot-mavlink-profile). They are here as
  values, and not as names of the header: a test must fail when somebody
  changes them.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AP_Vehicle/AP_Vehicle_ModeStatus.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_Vehicle_ModeStatus Status;
typedef Status::Class Class;

// the classes as numbers
static const uint8_t NOT_A_CLASS = 254;     // the class stays

// the bits of VX_FSAFE
static const uint8_t B_LOW = 0x01;
static const uint8_t B_CRITICAL = 0x02;
static const uint8_t B_FENCE = 0x04;
static const uint8_t B_NAVIGATION = 0x08;
static const uint8_t B_RC = 0x10;
static const uint8_t B_STATION = 0x20;
static const uint8_t B_TERRAIN = 0x40;

// The class of each mode reason. The state: no failsafe is active, and
// ModeReason::FAILSAFE is not a lost link
struct ReasonRow {
    uint8_t reason;
    uint8_t cls;
};
static const ReasonRow reasons[] = {
    { 0, 255 },             // UNKNOWN
    { 1, 8 },               // RC_COMMAND
    { 2, 9 },               // GCS_COMMAND
    { 3, 5 },               // RADIO_FAILSAFE
    { 4, 1 },               // BATTERY_FAILSAFE
    { 5, 6 },               // GCS_FAILSAFE
    { 6, 4 },               // EKF_FAILSAFE
    { 7, 4 },               // GPS_GLITCH
    { 8, 11 },              // MISSION_END
    { 9, 7 },               // THROTTLE_LAND_ESCAPE
    { 10, 3 },              // FENCE_BREACHED
    { 11, 13 },             // TERRAIN_FAILSAFE
    { 12, 14 },             // BRAKE_TIMEOUT
    { 13, 14 },             // FLIP_COMPLETE
    { 14, 15 },             // AVOIDANCE
    { 15, 14 },             // AVOIDANCE_RECOVERY
    { 16, 14 },             // THROW_COMPLETE
    { 17, 14 },             // TERMINATE
    { 18, 8 },              // TOY_MODE
    { 19, 14 },             // CRASH_FAILSAFE
    { 20, 14 },             // SOARING_FBW_B_WITH_MOTOR_RUNNING
    { 21, 14 },             // SOARING_THERMAL_DETECTED
    { 22, 14 },             // SOARING_THERMAL_ESTIMATE_DETERIORATED
    { 23, 14 },             // VTOL_FAILED_TRANSITION
    { 24, 14 },             // VTOL_FAILED_TAKEOFF
    { 25, 10 },             // FAILSAFE
    { 26, 0 },              // INITIALISED
    { 27, 14 },             // SURFACE_COMPLETE
    { 28, 14 },             // BAD_DEPTH
    { 29, 14 },             // LEAK_FAILSAFE
    { 30, 14 },             // SERVOTEST
    { 31, 0 },              // STARTUP
    { 32, 12 },             // SCRIPTING
    { 33, 14 },             // UNAVAILABLE
    { 34, 14 },             // AUTOROTATION_START
    { 35, 14 },             // AUTOROTATION_BAILOUT
    { 36, 14 },             // SOARING_ALT_TOO_HIGH
    { 37, 14 },             // SOARING_ALT_TOO_LOW
    { 38, 14 },             // SOARING_DRIFT_EXCEEDED
    { 39, NOT_A_CLASS },    // RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL
    { 40, NOT_A_CLASS },    // RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND
    { 41, 11 },             // MISSION_CMD
    { 42, 8 },              // FRSKY_COMMAND
    { 43, 14 },             // FENCE_RETURN_PREVIOUS_MODE
    { 44, NOT_A_CLASS },    // QRTL_INSTEAD_OF_RTL
    { 45, 11 },             // AUTO_RTL_EXIT
    { 46, NOT_A_CLASS },    // LOITER_ALT_REACHED_QLAND
    { 47, NOT_A_CLASS },    // LOITER_ALT_IN_VTOL
    { 48, 14 },             // RADIO_FAILSAFE_RECOVERY
    { 49, NOT_A_CLASS },    // QLAND_INSTEAD_OF_RTL
    { 50, 4 },              // DEADRECKON_FAILSAFE
    { 51, 6 },              // MODE_TAKEOFF_FAILSAFE
    { 52, 10 },             // DDS_COMMAND
    { 53, 8 },              // AUX_FUNCTION
    { 54, 14 },             // FIXED_WING_AUTOLAND
    { 55, NOT_A_CLASS },    // FENCE_REENABLE
    { 56, 10 },             // COMPANION_COMMAND
};

// the failsafes, from the most serious to the least serious
struct FailsafeRow {
    uint8_t cls;
    uint8_t reason;
    uint8_t bit;
};
static const FailsafeRow failsafes[] = {
    { 2, 4, B_CRITICAL },
    { 1, 4, B_LOW },
    { 3, 10, B_FENCE },
    { 4, 6, B_NAVIGATION },
    { 13, 11, B_TERRAIN },
    { 5, 3, B_RC },
    { 6, 5, B_STATION },
};

static bool is_failsafe(uint8_t cls)
{
    return (cls >= 1 && cls <= 6) || cls == 13;
}

static Status::Vehicle vehicle(uint8_t mode, uint8_t reason, uint8_t active = 0)
{
    Status::Vehicle v {};
    v.mode = mode;
    v.reason = ModeReason(reason);
    v.failsafes = active;
    return v;
}

// the fields of VX_MODE
static uint8_t cls(const Status &s)
{
    return uint32_t(s.mode_value()) & 0xFF;
}
static uint8_t before(const Status &s)
{
    return (uint32_t(s.mode_value()) >> 8) & 0xFF;
}
static uint8_t now(const Status &s)
{
    return (uint32_t(s.mode_value()) >> 16) & 0xFF;
}
static uint8_t raw(const Status &s)
{
    return uint32_t(s.mode_value()) >> 24;
}

// a vehicle that started in the mode 0, and that a pilot switched to the mode 5 at 1000 ms
static Status in_mode_5()
{
    Status s;
    s.update(10, vehicle(0, 26));
    s.update(1000, vehicle(5, 1));
    return s;
}

// a vehicle in the mode 6 because of a failsafe, from 2000 ms
static Status in_failsafe(const FailsafeRow &f)
{
    Status s = in_mode_5();
    s.update(2000, vehicle(6, f.reason, f.bit));
    return s;
}

// The compiler finds a new ModeReason here, because -Werror=switch is on. Then
// add a row to the table above, and a case here
static bool has_row(ModeReason r)
{
    switch (r) {
    case ModeReason::UNKNOWN:
    case ModeReason::RC_COMMAND:
    case ModeReason::GCS_COMMAND:
    case ModeReason::RADIO_FAILSAFE:
    case ModeReason::BATTERY_FAILSAFE:
    case ModeReason::GCS_FAILSAFE:
    case ModeReason::EKF_FAILSAFE:
    case ModeReason::GPS_GLITCH:
    case ModeReason::MISSION_END:
    case ModeReason::THROTTLE_LAND_ESCAPE:
    case ModeReason::FENCE_BREACHED:
    case ModeReason::TERRAIN_FAILSAFE:
    case ModeReason::BRAKE_TIMEOUT:
    case ModeReason::FLIP_COMPLETE:
    case ModeReason::AVOIDANCE:
    case ModeReason::AVOIDANCE_RECOVERY:
    case ModeReason::THROW_COMPLETE:
    case ModeReason::TERMINATE:
    case ModeReason::TOY_MODE:
    case ModeReason::CRASH_FAILSAFE:
    case ModeReason::SOARING_FBW_B_WITH_MOTOR_RUNNING:
    case ModeReason::SOARING_THERMAL_DETECTED:
    case ModeReason::SOARING_THERMAL_ESTIMATE_DETERIORATED:
    case ModeReason::VTOL_FAILED_TRANSITION:
    case ModeReason::VTOL_FAILED_TAKEOFF:
    case ModeReason::FAILSAFE:
    case ModeReason::INITIALISED:
    case ModeReason::SURFACE_COMPLETE:
    case ModeReason::BAD_DEPTH:
    case ModeReason::LEAK_FAILSAFE:
    case ModeReason::SERVOTEST:
    case ModeReason::STARTUP:
    case ModeReason::SCRIPTING:
    case ModeReason::UNAVAILABLE:
    case ModeReason::AUTOROTATION_START:
    case ModeReason::AUTOROTATION_BAILOUT:
    case ModeReason::SOARING_ALT_TOO_HIGH:
    case ModeReason::SOARING_ALT_TOO_LOW:
    case ModeReason::SOARING_DRIFT_EXCEEDED:
    case ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL:
    case ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND:
    case ModeReason::MISSION_CMD:
    case ModeReason::FRSKY_COMMAND:
    case ModeReason::FENCE_RETURN_PREVIOUS_MODE:
    case ModeReason::QRTL_INSTEAD_OF_RTL:
    case ModeReason::AUTO_RTL_EXIT:
    case ModeReason::LOITER_ALT_REACHED_QLAND:
    case ModeReason::LOITER_ALT_IN_VTOL:
    case ModeReason::RADIO_FAILSAFE_RECOVERY:
    case ModeReason::QLAND_INSTEAD_OF_RTL:
    case ModeReason::DEADRECKON_FAILSAFE:
    case ModeReason::MODE_TAKEOFF_FAILSAFE:
    case ModeReason::DDS_COMMAND:
    case ModeReason::AUX_FUNCTION:
    case ModeReason::FIXED_WING_AUTOLAND:
    case ModeReason::FENCE_REENABLE:
    case ModeReason::COMPANION_COMMAND:
        return true;
    }
    return false;
}

TEST(ModeStatus, TableHasEachReason)
{
    for (uint16_t r = 0; r < 256; r++) {
        uint8_t rows = 0;
        for (const ReasonRow &row : reasons) {
            rows += row.reason == r ? 1 : 0;
        }
        EXPECT_EQ(rows, has_row(ModeReason(r)) ? 1 : 0) << "reason " << r;
        // bits 24 to 30 can hold each reason
        EXPECT_FALSE(r > 127 && has_row(ModeReason(r))) << "reason " << r;
    }
}

TEST(ModeStatus, ClassNumbers)
{
    EXPECT_EQ(uint8_t(Class::NONE), 0);
    EXPECT_EQ(uint8_t(Class::BATTERY_LOW), 1);
    EXPECT_EQ(uint8_t(Class::BATTERY_CRITICAL), 2);
    EXPECT_EQ(uint8_t(Class::FENCE), 3);
    EXPECT_EQ(uint8_t(Class::NAVIGATION), 4);
    EXPECT_EQ(uint8_t(Class::RC_LOST), 5);
    EXPECT_EQ(uint8_t(Class::STATION_LINK_LOST), 6);
    EXPECT_EQ(uint8_t(Class::PILOT_STICK), 7);
    EXPECT_EQ(uint8_t(Class::PILOT_SWITCH), 8);
    EXPECT_EQ(uint8_t(Class::STATION_COMMAND), 9);
    EXPECT_EQ(uint8_t(Class::COMPANION), 10);
    EXPECT_EQ(uint8_t(Class::MISSION), 11);
    EXPECT_EQ(uint8_t(Class::SCRIPT), 12);
    EXPECT_EQ(uint8_t(Class::TERRAIN), 13);
    EXPECT_EQ(uint8_t(Class::OTHER), 14);
    EXPECT_EQ(uint8_t(Class::AVOIDANCE), 15);
    EXPECT_EQ(uint8_t(Class::UNKNOWN), 255);
}

TEST(ModeStatus, ClassOfEachReason)
{
    for (const ReasonRow &row : reasons) {
        // the mode changes from 5 to 7
        Status s = in_mode_5();
        s.update(3000, vehicle(7, row.reason));
        if (row.cls == NOT_A_CLASS) {
            EXPECT_EQ(cls(s), 8) << "reason " << unsigned(row.reason);
            EXPECT_EQ(s.mode_start_ms(), 1000U) << "reason " << unsigned(row.reason);
        } else {
            EXPECT_EQ(cls(s), row.cls) << "reason " << unsigned(row.reason);
            EXPECT_EQ(s.mode_start_ms(), 3000U) << "reason " << unsigned(row.reason);
        }
        // the start of the autopilot has no mode before
        EXPECT_EQ(before(s), row.cls == 0 ? 7 : 5) << "reason " << unsigned(row.reason);
        EXPECT_EQ(now(s), 7);
        EXPECT_EQ(raw(s), row.reason);
        EXPECT_GE(s.mode_value(), 0);
    }
}

TEST(ModeStatus, ReasonWithNoRowIsUnknown)
{
    for (uint16_t r = 57; r < 256; r++) {
        Status s = in_mode_5();
        s.update(3000, vehicle(7, r));
        EXPECT_EQ(cls(s), 255) << "reason " << r;
        // bit 31 is 0 for each number
        EXPECT_GE(s.mode_value(), 0) << "reason " << r;
        EXPECT_EQ(raw(s), r & 0x7F) << "reason " << r;
    }
}

// The return after a lost landing target has the same reason as the loss
// action of the companion. The companion did not select it
TEST(ModeStatus, LostLandingTarget)
{
    for (uint16_t active = 0; active < 128; active++) {
        Status s = in_mode_5();
        Status::Vehicle v = vehicle(6, 25, active);
        v.landing_target_lost = true;
        s.update(3000, v);
        EXPECT_EQ(cls(s), 14) << "active " << active;
        EXPECT_EQ(raw(s), 25);
        // with a low or a critical battery the reason is the battery
        Status t = in_mode_5();
        v = vehicle(6, 4, active);
        v.landing_target_lost = true;
        t.update(3000, v);
        EXPECT_EQ(cls(t), (active & B_CRITICAL) != 0 ? 2 : 1) << "active " << active;
    }
    // a different mode, and then the loss action of the companion
    Status s = in_mode_5();
    Status::Vehicle v = vehicle(6, 25);
    v.landing_target_lost = true;
    s.update(3000, v);
    s.update(4000, vehicle(4, 2));
    EXPECT_EQ(cls(s), 9);
    s.update(5000, vehicle(6, 25));
    EXPECT_EQ(cls(s), 10);
}

// the level of the battery comes from the state of the battery monitor
TEST(ModeStatus, BatteryLevel)
{
    for (uint16_t active = 0; active < 128; active++) {
        Status s = in_mode_5();
        s.update(3000, vehicle(6, 4, active));
        EXPECT_EQ(cls(s), (active & B_CRITICAL) != 0 ? 2 : 1) << "active " << active;
    }
}

// Rover has one reason for the two links. For the other vehicles this reason
// is the lost companion. Plane has one reason for the two links after a takeoff
TEST(ModeStatus, GeneralFailsafe)
{
    for (uint16_t active = 0; active < 128; active++) {
        const uint8_t lost = (active & B_RC) != 0 ? 5 : 6;
        for (const bool link_failsafe : { false, true }) {
            Status s = in_mode_5();
            Status::Vehicle v = vehicle(6, 25, active);
            v.link_failsafe = link_failsafe;
            s.update(3000, v);
            EXPECT_EQ(cls(s), link_failsafe ? lost : 10) << "active " << active;
        }
        Status t = in_mode_5();
        t.update(3000, vehicle(6, 51, active));
        EXPECT_EQ(cls(t), lost) << "active " << active;
    }

    // the second link is lost later. The vehicle did no action for it, so the class stays
    Status s = in_mode_5();
    s.update(3000, vehicle(6, 51, B_STATION));
    s.update(4000, vehicle(6, 51, B_STATION | B_RC));
    EXPECT_EQ(cls(s), 6);
    EXPECT_EQ(s.mode_start_ms(), 3000U);
}

TEST(ModeStatus, StartOfTheAutopilot)
{
    Status s;
    EXPECT_FALSE(s.valid());

    // the first call: the reason of the vehicle is UNKNOWN
    s.update(10, vehicle(3, 0));
    EXPECT_TRUE(s.valid());
    EXPECT_EQ(s.mode_value(), 0x00030300);
    EXPECT_EQ(s.mode_start_ms(), 10U);
    EXPECT_EQ(s.failsafe_value(), 0);
    EXPECT_EQ(s.fence_wait_value(), 0);

    // the initial mode is a different mode: there is no mode before
    s.update(20, vehicle(5, 26));
    EXPECT_EQ(s.mode_value(), 0x1A050500);

    // the mode switch of the pilot
    s.update(30, vehicle(2, 1));
    EXPECT_EQ(s.mode_value(), 0x01020508);
    EXPECT_EQ(s.mode_start_ms(), 30U);

    // no event, no change
    s.update(40, vehicle(2, 1));
    EXPECT_EQ(s.mode_value(), 0x01020508);
    EXPECT_EQ(s.mode_start_ms(), 30U);
}

// a source that is not a failsafe replaces the reason only with a real mode change
TEST(ModeStatus, PersonNeedsAModeChange)
{
    for (const FailsafeRow &f : failsafes) {
        for (const ReasonRow &row : reasons) {
            if (is_failsafe(row.cls) || row.cls == 0 || row.cls == NOT_A_CLASS) {
                continue;
            }
            Status same = in_failsafe(f);
            same.update(3000, vehicle(6, row.reason, f.bit));
            EXPECT_EQ(cls(same), f.cls) << "reason " << unsigned(row.reason);
            EXPECT_EQ(same.mode_start_ms(), 2000U);
            EXPECT_EQ(raw(same), row.reason);
            EXPECT_EQ(before(same), 5);
            EXPECT_EQ(now(same), 6);

            Status changed = in_failsafe(f);
            changed.update(3000, vehicle(9, row.reason, f.bit));
            EXPECT_EQ(cls(changed), row.cls) << "reason " << unsigned(row.reason);
            EXPECT_EQ(changed.mode_start_ms(), 3000U);
            EXPECT_EQ(raw(changed), row.reason);
            EXPECT_EQ(before(changed), 6);
            EXPECT_EQ(now(changed), 9);
        }
    }
}

// a failsafe replaces each other reason, also in the same mode
TEST(ModeStatus, FailsafeReplacesAPerson)
{
    for (const FailsafeRow &f : failsafes) {
        for (const ReasonRow &row : reasons) {
            if (is_failsafe(row.cls) || row.cls == NOT_A_CLASS) {
                continue;
            }
            for (const uint8_t mode : { 7, 9 }) {
                Status s = in_mode_5();
                s.update(2000, vehicle(7, row.reason));
                s.update(3000, vehicle(mode, f.reason, f.bit));
                EXPECT_EQ(cls(s), f.cls) << "reason " << unsigned(row.reason);
                EXPECT_EQ(s.mode_start_ms(), 3000U);
            }
        }
    }
}

// each pair of failsafes. The first row of the table is the most serious
TEST(ModeStatus, EachPairOfFailsafes)
{
    for (uint8_t i = 0; i < ARRAY_SIZE(failsafes); i++) {
        for (uint8_t k = 0; k < ARRAY_SIZE(failsafes); k++) {
            const FailsafeRow &first = failsafes[i];
            const FailsafeRow &second = failsafes[k];
            if (i == 0 && k == 1) {
                // the critical level stays active in the monitor, so the
                // class of a second battery failsafe is also critical
                Status s = in_failsafe(first);
                s.update(3000, vehicle(9, 4, B_LOW | B_CRITICAL));
                EXPECT_EQ(cls(s), 2);
                EXPECT_EQ(s.mode_start_ms(), 2000U);
                continue;
            }
            for (const bool mode_changes : { false, true }) {
                for (const bool first_ended : { false, true }) {
                    Status s = in_failsafe(first);
                    ASSERT_EQ(cls(s), first.cls);
                    const uint8_t active = first_ended ? second.bit : first.bit | second.bit;
                    s.update(3000, vehicle(mode_changes ? 9 : 6, second.reason, active));

                    // the failsafe that changes the mode is the reason. In the same mode the
                    // more serious one is. It is not important if the first one is active now
                    const bool replaces = k < i || (k > i && mode_changes);
                    EXPECT_EQ(cls(s), replaces ? second.cls : first.cls)
                            << "first " << unsigned(first.cls) << " second " << unsigned(second.cls)
                            << " mode changes " << mode_changes << " first ended " << first_ended;
                    EXPECT_EQ(s.mode_start_ms(), replaces ? 3000U : 2000U);
                    // the raw reason and the modes always follow the vehicle
                    EXPECT_EQ(raw(s), second.reason);
                    EXPECT_EQ(now(s), mode_changes ? 9 : 6);
                    EXPECT_EQ(before(s), mode_changes ? 6 : 5);
                }
            }
        }
    }
}

// a new mode of the same failsafe is the same reason, also if the failsafe is
// not active now: the return after a fence stop, inside the fence
TEST(ModeStatus, SameFailsafeInANewMode)
{
    for (const FailsafeRow &f : failsafes) {
        if (f.cls == 2) {
            // no critical level means a low level: EachPairOfFailsafes
            continue;
        }
        Status s = in_failsafe(f);
        s.update(3000, vehicle(9, f.reason));
        EXPECT_EQ(cls(s), f.cls);
        EXPECT_EQ(s.mode_start_ms(), 2000U);
        EXPECT_EQ(before(s), 6);
        EXPECT_EQ(now(s), 9);
    }
}

// a low battery return goes on through a fence: the raw reason is the fence, the class is the battery
TEST(ModeStatus, LowBatteryReturnAtAFence)
{
    Status s = in_mode_5();
    s.update(2000, vehicle(6, 4, B_LOW));
    EXPECT_EQ(s.mode_value(), 0x04060501);
    s.update(3000, vehicle(6, 10, B_LOW | B_FENCE));
    EXPECT_EQ(s.mode_value(), 0x0A060501);
    EXPECT_EQ(s.mode_start_ms(), 2000U);

    // the critical level lands the vehicle
    s.update(4000, vehicle(9, 4, B_CRITICAL | B_FENCE));
    EXPECT_EQ(s.mode_value(), 0x04090602);
    EXPECT_EQ(s.mode_start_ms(), 4000U);
}

// the return around obstacles has its own value, and it does not change the class
TEST(ModeStatus, ReturnState)
{
    Status s = in_mode_5();
    EXPECT_EQ(s.return_value(), 0);
    Status::Vehicle v = vehicle(6, 3, 0);
    v.return_value = 0x1003;
    v.return_start_ms = 1234;
    s.update(2000, v);
    EXPECT_EQ(s.return_value(), 0x1003);
    EXPECT_EQ(s.return_start_ms(), 1234U);
    const int32_t mode_value = s.mode_value();
    v.return_value = 0x1006;
    v.return_start_ms = 2345;
    s.update(3000, v);
    EXPECT_EQ(s.return_value(), 0x1006);
    EXPECT_EQ(s.return_start_ms(), 2345U);
    EXPECT_EQ(s.mode_value(), mode_value);
    EXPECT_EQ(s.mode_start_ms(), 2000U);
    s.update(4000, vehicle(6, 3, 0));
    EXPECT_EQ(s.return_value(), 0);
}

// a fence stop, the wait, the return on the same way, then a low battery
TEST(ModeStatus, FenceWaitAndReturn)
{
    Status s = in_mode_5();
    Status::Vehicle v = vehicle(17, 10, B_FENCE);
    v.fence_wait_s = 300;
    s.update(2000, v);
    EXPECT_EQ(s.mode_value(), 0x0A110503);
    EXPECT_EQ(s.failsafe_value(), 4);
    EXPECT_EQ(s.fence_wait_value(), 300);

    // the time goes on in each call, also with no other change
    v.fence_wait_s = 299;
    s.update(3000, v);
    EXPECT_EQ(s.fence_wait_value(), 299);

    // the return is the same reason
    s.update(302000, vehicle(21, 10, B_FENCE));
    EXPECT_EQ(s.mode_value(), 0x0A151103);
    EXPECT_EQ(s.mode_start_ms(), 2000U);
    EXPECT_EQ(s.fence_wait_value(), 0);

    s.update(303000, vehicle(6, 4, B_LOW));
    EXPECT_EQ(s.mode_value(), 0x04061501);
}

// in the wait at a fence, and in the return after it, a different failsafe
// selects LAND. The fence is still active. The class is not the fence, so the
// landing does not look like the return after the wait
TEST(ModeStatus, OtherFailsafeEndsTheFenceWait)
{
    for (const FailsafeRow &f : failsafes) {
        if (f.cls == 3) {
            continue;
        }
        for (const uint8_t mode_in_the_breach : { 17, 21 }) {
            Status s = in_mode_5();
            s.update(2000, vehicle(17, 10, B_FENCE));
            s.update(3000, vehicle(mode_in_the_breach, 10, B_FENCE));
            ASSERT_EQ(cls(s), 3);
            ASSERT_EQ(s.mode_start_ms(), 2000U);

            s.update(4000, vehicle(9, f.reason, B_FENCE | f.bit));
            EXPECT_EQ(cls(s), f.cls);
            EXPECT_EQ(s.mode_start_ms(), 4000U);
            EXPECT_EQ(before(s), mode_in_the_breach);
            EXPECT_EQ(now(s), 9);
        }
    }
}

// the critical level can come with no new mode and no new reason
TEST(ModeStatus, CriticalLevelInTheSameMode)
{
    Status s = in_mode_5();
    s.update(2000, vehicle(6, 4, B_LOW));
    s.update(2500, vehicle(6, 4, B_LOW));
    EXPECT_EQ(cls(s), 1);
    EXPECT_EQ(s.mode_start_ms(), 2000U);
    s.update(3000, vehicle(6, 4, B_CRITICAL));
    EXPECT_EQ(cls(s), 2);
    EXPECT_EQ(s.mode_start_ms(), 3000U);
    // it stays, also if a person resets the charge
    s.update(4000, vehicle(6, 4, 0));
    EXPECT_EQ(cls(s), 2);
    EXPECT_EQ(s.mode_start_ms(), 3000U);

    // a person took the mode: the critical level with no action is not the reason
    Status p = in_mode_5();
    p.update(2000, vehicle(6, 4, B_LOW));
    p.update(2500, vehicle(9, 1, B_LOW));
    p.update(3000, vehicle(9, 1, B_CRITICAL));
    EXPECT_EQ(cls(p), 8);
    EXPECT_EQ(p.failsafe_value(), 2);
}

// the next part of a return keeps the class of the return, with its start
TEST(ModeStatus, NextPartOfAReturn)
{
    for (const ReasonRow &row : reasons) {
        if (row.cls != NOT_A_CLASS) {
            continue;
        }
        for (const FailsafeRow &f : failsafes) {
            Status s = in_failsafe(f);
            s.update(3000, vehicle(9, row.reason));
            EXPECT_EQ(cls(s), f.cls) << "reason " << unsigned(row.reason);
            EXPECT_EQ(s.mode_start_ms(), 2000U);
            EXPECT_EQ(raw(s), row.reason);
            EXPECT_EQ(before(s), 6);
            EXPECT_EQ(now(s), 9);
        }
    }
}

// Plane: RTL selects QRTL when it starts. set_mode() calls update() at its
// start, so the class of the RTL is not lost
TEST(ModeStatus, ModeThatSelectsADifferentMode)
{
    Status s = in_mode_5();
    s.update(2000, vehicle(11, 2));     // in set_mode(QRTL), which RTL calls
    s.update(2003, vehicle(21, 44));    // the next regular call
    EXPECT_EQ(s.mode_value(), 0x2C150B09);
    EXPECT_EQ(s.mode_start_ms(), 2000U);
}

// a source selects the present mode, and the vehicle keeps the older reason
TEST(ModeStatus, NoteInTheSameMode)
{
    // Plane in RTL because of the RC loss. Then the battery is low
    Status s = in_mode_5();
    s.update(2000, vehicle(11, 3, B_RC));
    s.note(3000, vehicle(11, 3, B_RC | B_LOW), ModeReason::BATTERY_FAILSAFE);
    EXPECT_EQ(s.mode_value(), 0x040B0501);
    EXPECT_EQ(s.mode_start_ms(), 3000U);
    // the next call has the older reason of the vehicle: it is not an event
    s.update(3003, vehicle(11, 3, B_RC | B_LOW));
    EXPECT_EQ(s.mode_value(), 0x040B0501);
    // the critical level, with no new mode
    s.update(4000, vehicle(11, 3, B_RC | B_CRITICAL));
    EXPECT_EQ(cls(s), 2);

    // a person who selects the same mode is not the reason
    s.note(5000, vehicle(11, 3, B_RC | B_CRITICAL), ModeReason::RC_COMMAND);
    EXPECT_EQ(cls(s), 2);
    EXPECT_EQ(raw(s), 1);
    EXPECT_EQ(s.mode_start_ms(), 4000U);
}

// Copter: AUTO (3) and AUTO_RTL (27) are one mode, so the vehicle can keep the older reason
TEST(ModeStatus, NoteOfAutoRtl)
{
    // the pilot selected AUTO, then the station starts the return
    Status s = in_mode_5();
    s.update(2000, vehicle(3, 1));
    s.note(3000, vehicle(27, 1), ModeReason::GCS_COMMAND);
    EXPECT_EQ(s.mode_value(), 0x021B0309);
    s.update(3003, vehicle(27, 1));
    EXPECT_EQ(s.mode_value(), 0x021B0309);
    EXPECT_EQ(s.mode_start_ms(), 3000U);

    // the mission leaves the return
    s.note(4000, vehicle(3, 1), ModeReason::AUTO_RTL_EXIT);
    EXPECT_EQ(s.mode_value(), 0x2D031B0B);
    s.update(4003, vehicle(3, 1));
    EXPECT_EQ(s.mode_value(), 0x2D031B0B);
    EXPECT_EQ(s.mode_start_ms(), 4000U);
}

TEST(ModeStatus, FailsafeBits)
{
    for (uint16_t c = 0; c < 256; c++) {
        uint8_t want = 0;
        for (const FailsafeRow &f : failsafes) {
            if (f.cls == c) {
                want = f.bit;
            }
        }
        EXPECT_EQ(Status::bit(Class(c)), want) << "class " << c;

        Status::Vehicle v {};
        v.set_failsafe(Class(c), false);
        EXPECT_EQ(v.failsafes, 0);
        v.set_failsafe(Class::RC_LOST, true);
        v.set_failsafe(Class(c), true);
        EXPECT_EQ(v.failsafes, want | B_RC) << "class " << c;
    }
}

// the bits follow the state of the vehicle, and not the mode
TEST(ModeStatus, FailsafeValue)
{
    for (uint16_t active = 0; active < 256; active++) {
        Status s = in_mode_5();
        const int32_t mode_value = s.mode_value();
        s.update(2000, vehicle(5, 1, active));
        EXPECT_EQ(s.failsafe_value(), active & 0x7F);
        EXPECT_EQ(s.mode_value(), mode_value);
        s.update(3000, vehicle(5, 1, 0));
        EXPECT_EQ(s.failsafe_value(), 0);
    }
}

TEST(ModeStatus, Repeat)
{
    // the first send is 100 ms after the boot or later
    Status::Repeat r;
    EXPECT_FALSE(r.sent_nonzero());
    EXPECT_FALSE(r.due(99, 0, 0));
    EXPECT_TRUE(r.due(100, 0, 0));
    r.sent(100, 0, 0);
    EXPECT_FALSE(r.sent_nonzero());

    // the same value: 1 Hz
    EXPECT_FALSE(r.due(1099, 0, 0));
    EXPECT_TRUE(r.due(1100, 0, 0));

    // a different value: at once, but 100 ms or more after the last send
    EXPECT_FALSE(r.due(199, 7, 0));
    EXPECT_TRUE(r.due(200, 7, 0));
    r.sent(200, 7, 0);
    EXPECT_TRUE(r.sent_nonzero());

    // the same value with a different start of the reason is a change
    EXPECT_FALSE(r.due(300, 7, 0));
    EXPECT_FALSE(r.due(299, 7, 250));
    EXPECT_TRUE(r.due(300, 7, 250));

    // the counter of the milliseconds starts again at 0
    r.sent(0xFFFFFF00U, 7, 0);
    EXPECT_FALSE(r.due(0xFFFFFF00U + 999U, 7, 0));
    EXPECT_TRUE(r.due(0xFFFFFF00U + 1000U, 7, 0));
}

AP_GTEST_MAIN()
