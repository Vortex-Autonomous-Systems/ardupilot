#pragma once

#include <stdint.h>
#include <AP_Common/AP_Common.h>
#include <AP_Common/ExpandingString.h>

/*
  Vortex: the list of the fence names for a text to the operator, for
  example "Max Alt, Circle and Polygon fences". A unit test includes this
  header.
 */
class AC_Fence_Names
{
public:
    // Adds the names of the fences to msg. A bit that has no name is not a
    // fence: it adds nothing
    static void add(uint8_t fences, ExpandingString &msg)
    {
        // the sequence of the AC_FENCE_TYPE bits
        static const char *const names[] = {
            "Max Alt",
            "Circle",
            "Polygon",
            "Min Alt",
        };
        fences &= (1U << ARRAY_SIZE(names)) - 1U;
        if (fences == 0) {
            return;
        }
        uint8_t i = 0;
        uint8_t nfences = 0;
        while (fences != 0) {
            if (fences & 0x1) {
                if (nfences > 0) {
                    if (!(fences & ~1U)) {
                        msg.printf(" and ");
                    } else {
                        msg.printf(", ");
                    }
                }
                msg.printf("%s", names[i]);
                nfences++;
            }
            fences >>= 1;
            i++;
        }
        msg.printf(" fence");
        if (nfences > 1) {
            msg.printf("s");
        }
    }
};
