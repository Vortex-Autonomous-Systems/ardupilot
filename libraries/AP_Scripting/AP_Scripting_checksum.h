#pragma once

#include <stdint.h>

/*
  Vortex: the checksum of a set of scripts (SCR_LD_CHECKSUM,
  SCR_RUN_CHECKSUM).

  The value is the sum of (CRC32 + 1) over the scripts, modulo 2^32. The
  CRC32 is crc_crc32() with the start value 0 and no final XOR, as
  AP_Filesystem::crc32() calculates it. The parameter holds the lowest 23
  bits.

  In Python, for the bytes of each file:
    crc = zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF
    total = (total + crc + 1) & 0xFFFFFFFF
  and then: total & 0x007FFFFF

  - The sum does not depend on the sequence of the scripts.
  - Two equal files do not cancel each other, as they do with an XOR.
  - The 1 counts the script. So a file with the CRC32 0 (an empty file)
    also changes the value.

  The value finds a wrong, a missing or an additional file. It has only 23
  bits and it is not a signature: it cannot stop a person or a program that
  makes a file with a selected CRC32.
 */
class AP_Scripting_Checksum {
public:
    // 23 bits: a float parameter over MAVLink holds these exactly
    static constexpr uint32_t PARAM_MASK = 0x007FFFFF;

    // the parameter value that switches the check off
    static constexpr int32_t NO_PIN = -1;

    void clear() { sum = 0; }
    void add(uint32_t crc) { sum += crc + 1U; }
    void remove(uint32_t crc) { sum -= crc + 1U; }

    // the value for the parameter
    uint32_t param_value() const { return sum & PARAM_MASK; }

    // true if there is no pin, or if the value is the pin
    static bool agrees(int32_t pin, uint32_t value)
    {
        return pin == NO_PIN || (uint32_t(pin) & PARAM_MASK) == (value & PARAM_MASK);
    }

    // true if the vehicle must have a pin and has none: a companion can copy a
    // script and then start the vehicle again. With no pin this script runs,
    // with each right of the vehicle (R1, R5)
    static bool pin_absent(bool scripting_on, bool companion_link, int32_t pin)
    {
        return scripting_on && companion_link && pin == NO_PIN;
    }

private:
    uint32_t sum = 0;
};
