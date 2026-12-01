#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/*
  AP_BuildIdentity reports the full source commit, whether the work tree
  was dirty, and a SHA-256 of the firmware image measured at boot.

  On ChibiOS it hashes the flash image, which needs the image in internal
  flash only (no external flash) and room for the code (boards over 1 MB).
 */
#ifndef AP_BUILD_IDENTITY_ENABLED
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(HAL_BUILD_AP_PERIPH)
#define AP_BUILD_IDENTITY_ENABLED 1
#elif CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS && !defined(HAL_BUILD_AP_PERIPH) && !defined(HAL_BOOTLOADER_BUILD) && HAL_PROGRAM_SIZE_LIMIT_KB > 1024 && EXT_FLASH_SIZE_MB == 0
#define AP_BUILD_IDENTITY_ENABLED 1
#else
#define AP_BUILD_IDENTITY_ENABLED 0
#endif
#endif

// the vendor line reported in @SYS/build.json (vortex-contracts
// cloud-gcs-firmware-manifest: vortex, upstream or unknown)
#ifndef AP_BUILD_IDENTITY_VENDOR_LINE
#define AP_BUILD_IDENTITY_VENDOR_LINE "vortex"
#endif
