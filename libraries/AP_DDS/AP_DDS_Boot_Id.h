/*
  Vortex: a number that is different at each boot. The companion compares it
  with the number that it had before: a different number shows that the
  autopilot started again, also after a restart that was too short for a loss
  of the DDS session. This class does not depend on DDS.
 */
#pragma once

#include <stdint.h>

class AP_DDS_Boot_Id
{
public:
    // The low 8 bits come from the count of the boots, so two boots with a
    // count that increases never have the same number. The high 24 bits come
    // from the random generator and the time of the start: they are for a
    // count that starts again (erased parameters). Never 0
    static uint32_t make(const uint32_t random, const uint32_t time_us, const uint32_t boot_count)
    {
        const uint32_t id = ((random ^ time_us) << 8) | (boot_count & 0xFF);
        return id != 0 ? id : UINT32_MAX;
    }
};
