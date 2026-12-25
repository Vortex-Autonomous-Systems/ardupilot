/*
  Vortex: the two time limits of the companion watchdog, DDS_SP_TIMEOUT and
  DDS_HB_TIMEOUT, in ms.

  A limit is never off. The vehicle does not arm with a wrong value. A wrong
  value that comes in flight does not change the safety: the default value
  then operates. It is always the same value, also after a reboot. So nobody
  must know which value was there before.

  The largest values: with 10 m/s a vehicle with a dead setpoint stream flies
  10 m in 1 s, and one with a dead companion 100 m in 10 s.
 */
#pragma once

#include <stdint.h>

class AP_ExternalControl_TimeLimit
{
public:
    static constexpr int16_t SETPOINT_DEFAULT_MS = 500;
    static constexpr int16_t SETPOINT_MAX_MS = 1000;
    static constexpr int16_t HEARTBEAT_DEFAULT_MS = 5000;
    static constexpr int16_t HEARTBEAT_MAX_MS = 10000;

    static bool setpoint_good(const int16_t parameter)
    {
        return parameter > 0 && parameter <= SETPOINT_MAX_MS;
    }

    static bool heartbeat_good(const int16_t parameter)
    {
        return parameter > 0 && parameter <= HEARTBEAT_MAX_MS;
    }

    // the limit that operates
    static uint16_t setpoint_ms(const int16_t parameter)
    {
        return setpoint_good(parameter) ? uint16_t(parameter) : uint16_t(SETPOINT_DEFAULT_MS);
    }

    static uint16_t heartbeat_ms(const int16_t parameter)
    {
        return heartbeat_good(parameter) ? uint16_t(parameter) : uint16_t(HEARTBEAT_DEFAULT_MS);
    }
};
