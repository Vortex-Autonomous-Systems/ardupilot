#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_EXTERNAL_CONTROL_ENABLED
#define AP_EXTERNAL_CONTROL_ENABLED 1
#endif

// Vortex: the watchdogs, the wait after a loss, the fence rule, the arm request
// and the update lock. Only AP_DDS uses them: without it no heartbeat, no
// setpoint, no arm request and no DDS_ parameter comes.
// A build for a small flash with no AP_DDS leaves them out, and the functions of
// the vehicle that only they call do nothing. The rules for the
// MAVLink link of the companion stay. Copter also keeps fence_limits_distance()
#ifndef AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
#if defined(AP_DDS_ENABLED) && AP_DDS_ENABLED
#define AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED AP_EXTERNAL_CONTROL_ENABLED
#else
#define AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED (AP_EXTERNAL_CONTROL_ENABLED && (HAL_PROGRAM_SIZE_LIMIT_KB > 1024))
#endif
#endif


