/*
  Vortex F-19 (stopped stream fault): does the agent acknowledge the
  reliable output stream? The stream has a window of 8 messages. When the
  link loses all of them, the agent does not know that they exist, and the
  vehicle sends no more: only a heartbeat of the stream starts it again.
  The client library sends that heartbeat 200 ms after its last call, but
  the DDS thread calls it each 2 to 3 ms, so the time never ends. The pings do
  not use the stream, so they do not show the fault.
  This class says when the vehicle must ask the agent for an acknowledge,
  and when the stream is lost. It does not depend on DDS.
 */
#pragma once

#include <stdint.h>

class AP_DDS_Stream_Watch
{
public:
    // the time with no progress before each request. It is the heartbeat
    // time of the library (UCLIENT_MIN_HEARTBEAT_TIME_INTERVAL)
    static constexpr uint32_t ASK_MS = 200;
    // the requests with no progress before the stream is lost: 2.2 s. The
    // count, and not the time, is the limit: a DDS thread that stops for a
    // moment has not asked
    static constexpr uint8_t ASKS_MAX = 10;

    // a new session starts
    void reset()
    {
        waiting = false;
        asks = 0;
    }

    // Call it before each run of the session, with the sequence numbers of
    // the last sent and the last acknowledged message. Returns true if the
    // vehicle must ask for an acknowledge now
    bool ask(const uint32_t time_ms, const uint16_t sent, const uint16_t acknowledged)
    {
        if (sent == acknowledged) {
            // no message waits
            reset();
            return false;
        }
        if (!waiting || acknowledged != last_acknowledged) {
            // the first message that waits, or progress
            waiting = true;
            last_acknowledged = acknowledged;
            ask_ms = time_ms;
            asks = 0;
            return false;
        }
        if (time_ms - ask_ms < ASK_MS) {
            return false;
        }
        ask_ms = time_ms;
        if (asks <= ASKS_MAX) {
            asks++;
        }
        return true;
    }

    // true if the agent did not answer ASKS_MAX requests
    bool lost() const
    {
        return asks > ASKS_MAX;
    }

private:
    bool waiting = false;
    uint16_t last_acknowledged = 0;
    uint32_t ask_ms = 0;
    uint8_t asks = 0;
};
