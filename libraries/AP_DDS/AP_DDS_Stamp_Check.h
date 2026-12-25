/*
  Vortex F-19 (CR-0023, late target fault): is a setpoint of the companion
  late? In a loss of the link that is too short to end the session, the
  agent keeps the messages of the companion and sends them after it. A
  position target that is up to 2.4 s old then flies the vehicle.
  The companion writes the vehicle time into the stamp of each setpoint. It
  gets that time from /ap/time. This class compares the stamp with the
  clocks of the vehicle. A stamp of 0 means "no check".

  /ap/time is the UTC time, or the time since the boot while the UTC time is
  not known. So it steps forward one time, at the first GPS time, and this
  can occur in flight. A companion that did not see the step stamps with the
  time since the boot. Thus a stamp is good if it is fresh on one of the two
  clocks. They cannot be mixed up: AP_RTC accepts no UTC time before 2022.
  This class does not depend on DDS.
 */
#pragma once

#include <stdint.h>

class AP_DDS_Stamp_Check
{
public:
    // The largest age of a setpoint. It is the default of DDS_SP_TIMEOUT: a
    // stream with a longer gap already holds
    static constexpr uint32_t AGE_MAX_MS = 500;
    // The largest time ahead of the vehicle, for the drift of the clock of
    // the companion
    static constexpr uint32_t AHEAD_MAX_MS = 500;
    // The agent keeps a message for 2.4 s at most. An older stamp is not from
    // a late message: it is not the time of the vehicle
    static constexpr uint32_t LATE_MAX_MS = 10000;

    enum class Verdict : uint8_t {
        NO_CHECK,   // the stamp is 0
        FRESH,
        LATE,       // the message is older than AGE_MAX_MS
        WRONG,      // the stamp is not a time of this vehicle
    };

    // boot_us: the time since the boot. utc_us: the UTC time, 0 if it is not
    // known. The seconds of the stamp are a signed 32 bit value that wraps in
    // 2038. The seconds of /ap/time wrap in the same way
    static Verdict check(const int32_t sec, const uint32_t nanosec, const uint64_t boot_us, const uint64_t utc_us)
    {
        if (sec == 0 && nanosec == 0) {
            return Verdict::NO_CHECK;
        }
        if (nanosec >= 1000000000UL) {
            return Verdict::WRONG;
        }
        const uint64_t stamp_us = microseconds(sec, nanosec);
        const Verdict verdict = compare(stamp_us, boot_us);
        if (verdict == Verdict::WRONG && utc_us != 0) {
            return compare(stamp_us, utc_us);
        }
        return verdict;
    }

    // The time since the boot, in ms, of a measurement with this stamp. The
    // clock of the vehicle for sensor data is the time since the boot. False:
    // the stamp gives no time. This includes a stamp of 0 and a late one. A
    // stamp ahead of the vehicle gives the time now
    static bool boot_time_ms(const int32_t sec, const uint32_t nanosec, const uint64_t boot_us, const uint64_t utc_us,
                             uint32_t &time_ms)
    {
        if (check(sec, nanosec, boot_us, utc_us) != Verdict::FRESH) {
            return false;
        }
        const uint64_t stamp_us = microseconds(sec, nanosec);
        const uint64_t clock_us = compare(stamp_us, boot_us) == Verdict::FRESH ? boot_us : utc_us;
        const uint64_t age_us = clock_us > stamp_us ? clock_us - stamp_us : 0;
        if (age_us > boot_us) {
            // before the boot
            return false;
        }
        time_ms = uint32_t((boot_us - age_us) / 1000U);
        return true;
    }

private:
    static uint64_t microseconds(const int32_t sec, const uint32_t nanosec)
    {
        return uint64_t(uint32_t(sec)) * 1000000ULL + nanosec / 1000U;
    }

    static Verdict compare(const uint64_t stamp_us, const uint64_t clock_us)
    {
        if (stamp_us > clock_us) {
            return stamp_us - clock_us <= AHEAD_MAX_MS * 1000ULL ? Verdict::FRESH : Verdict::WRONG;
        }
        const uint64_t age_us = clock_us - stamp_us;
        if (age_us <= AGE_MAX_MS * 1000ULL) {
            return Verdict::FRESH;
        }
        return age_us <= LATE_MAX_MS * 1000ULL ? Verdict::LATE : Verdict::WRONG;
    }
};
