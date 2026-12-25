#pragma once

#include <stdint.h>

/*
  Vortex: the times at which a driver searches for its MAVLink device in the
  routing table, and at which it asks the device for its information. The
  gimbal (AP_Mount_MAVLink) and the camera (AP_Camera_MAVLinkCamV2) use it.

  - No search in the first 10 s after the boot, so that a person can read the
    first texts.
  - Then a search at each call, up to 60 s after the boot, and always while
    the vehicle is disarmed.
  - Later, while the vehicle is armed, one search each 10 s. A device that
    starts late or that is connected late is thus found in the flight.
  - A device that answered is found. The driver completes its start at once,
    and then it searches no more.

  The class uses only its arguments, so that a unit test can prove it.
 */
class GCS_DeviceSearch
{
public:
    static constexpr uint32_t FIRST_MS = 10000;
    static constexpr uint32_t ALWAYS_UNTIL_MS = 60000;
    static constexpr uint32_t ARMED_INTERVAL_MS = 10000;

    // Returns true if the driver searches now. answered: the device gave its information
    bool due(uint32_t now_ms, bool armed, bool answered)
    {
        if (now_ms < FIRST_MS) {
            return false;
        }
        const bool slow = armed && now_ms > ALWAYS_UNTIL_MS && !answered;
        if (slow && now_ms - last_ms < ARMED_INTERVAL_MS) {
            return false;
        }
        last_ms = now_ms;
        return true;
    }

private:
    uint32_t last_ms = 0;       // the last search
};
