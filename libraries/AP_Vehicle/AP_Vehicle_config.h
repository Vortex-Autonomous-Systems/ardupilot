#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_VEHICLE_ENABLED
#define AP_VEHICLE_ENABLED 1
#endif

// Vortex: the reason of the mode and the active failsafes for a program
// (VX_MODE, VX_FSAFE, VX_FWAIT and VX_RETURN, see GCS_Companion.cpp). They
// change no flight, so a small flash does not have them
#ifndef AP_VEHICLE_MODE_STATUS_ENABLED
#define AP_VEHICLE_MODE_STATUS_ENABLED (AP_VEHICLE_ENABLED && HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
#endif

// Vortex: the texts and VX_POS for a position that is only estimated, or that
// the estimator moved (AP_Vehicle_PositionWatch.h)
#ifndef AP_VEHICLE_POSITION_WATCH_ENABLED
#define AP_VEHICLE_POSITION_WATCH_ENABLED AP_VEHICLE_MODE_STATUS_ENABLED
#endif
