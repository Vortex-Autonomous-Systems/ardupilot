/*
  Vortex F-19 (old message fault): which entities (readers or repliers)
  the present DDS session made. The agent keeps the entities of the last
  session while the link is down, with the messages that it could not send.
  When the link comes back it sends them in the new session, before the
  client makes its entities again. A setpoint from before the loss must not
  fly the vehicle, and a command from before the loss must not run. So a
  message counts only for an entity that this session made. This class does
  not depend on DDS.
 */
#pragma once

#include <stdint.h>

class AP_DDS_Entity_Gate
{
public:
    // the ids from 0 to MAX_ENTITIES - 1 are possible
    static constexpr uint8_t MAX_ENTITIES = 32;

    // a new session starts: it has no entity
    void close_all()
    {
        made = 0;
    }

    // the agent confirmed that it made this entity in this session
    void open(const uint16_t id)
    {
        if (id < MAX_ENTITIES) {
            made |= 1U << id;
        }
    }

    // true if a message for this entity counts
    bool is_open(const uint16_t id) const
    {
        return id < MAX_ENTITIES && (made & (1U << id)) != 0;
    }

private:
    uint32_t made = 0;
};
