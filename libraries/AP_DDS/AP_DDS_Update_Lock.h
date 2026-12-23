/*
  Vortex S-150: the saved value of the update lock (DDS_UPD_LOCK) for the
  time before the DDS client loads its parameters. The vehicle makes the
  DDS client at the end of its boot. A motor output that starts earlier
  (the ESC calibration at the boot) must also see the lock.
 */
#pragma once

#include <stdint.h>

#include "AP_DDS_config.h"

#if AP_DDS_ENABLED && AP_DDS_COMPANION_CONTROL_ENABLED

namespace AP_DDS_Update_Lock
{

// the index of the DDS group in AP_Vehicle::var_info
static constexpr uint8_t DDS_GROUP_INDEX = 18;
// the index of _UPD_LOCK in AP_DDS_Client::var_info
static constexpr uint8_t PARAM_INDEX = 41;

// the lease that is saved in storage, s. 0 if there is none. Main thread,
// after the vehicle loaded its parameters
int16_t saved_lease_s();

}

#else

namespace AP_DDS_Update_Lock
{

// a build with no companion control has no lease
inline int16_t saved_lease_s()
{
    return 0;
}

}

#endif // AP_DDS_ENABLED && AP_DDS_COMPANION_CONTROL_ENABLED
