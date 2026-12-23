/*
  Vortex F-19 (M-5): the limit of the texts of one DDS service. A companion
  can call a service many times in a second. Its texts must not push a text
  of a failsafe out of the text queue. This class does not depend on DDS.
 */
#pragma once

#include <stdint.h>

class AP_DDS_Text_Limit
{
public:
    // Ask before each text. Returns true if the text can go out now.
    // not_sent is then the number of the texts since the last one that did
    // not go out
    bool allow(const uint32_t time_ms, const uint32_t interval_ms, uint16_t &not_sent)
    {
        if (sent && time_ms - last_ms < interval_ms) {
            if (count < UINT16_MAX) {
                count++;
            }
            return false;
        }
        not_sent = count;
        count = 0;
        sent = true;
        last_ms = time_ms;
        return true;
    }

private:
    bool sent = false;
    uint32_t last_ms = 0;
    uint16_t count = 0;
};
