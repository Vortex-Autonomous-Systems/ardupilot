/*
  Vortex: the counters of the DDS link for the log record DDSL. The DDS
  thread writes them, and the main thread reads them for the record. The main
  thread must never wait for a DDS call, so each value is atomic and there is
  no semaphore. A DDS thread that stopped thus shows in the log: its count of
  loops stays. This class only counts. It does not depend on DDS.
 */
#pragma once

#include <stdint.h>

#include <atomic>

class AP_DDS_Link_Count
{
public:
    // ---- the DDS thread ----

    // one more loop of the thread, with and without a session
    void loop()
    {
        loops++;
    }

    // a message asked for its place in the output stream. ok: it got one
    void prepared(const bool ok)
    {
        if (!ok) {
            failed_prepares++;
        }
    }

    // the transport did not take a packet
    void send_failed()
    {
        failed_sends++;
    }

    // the last sent and the last acknowledged message of the reliable output
    // stream. One value has the two numbers, so they are always a pair
    void stream(const uint16_t sent, const uint16_t acknowledged)
    {
        sequences = (uint32_t(sent) << 16) | acknowledged;
    }

    // ---- the main thread ----

    struct Values {
        uint32_t loops;
        uint32_t failed_prepares;
        uint32_t failed_sends;
        uint16_t sent;
        uint16_t acknowledged;
    };

    // Returns false if the DDS thread made no loop: DDS does not run
    bool get(Values &values) const
    {
        const uint32_t pair = sequences;
        values.loops = loops;
        values.failed_prepares = failed_prepares;
        values.failed_sends = failed_sends;
        values.sent = uint16_t(pair >> 16);
        values.acknowledged = uint16_t(pair & 0xFFFFU);
        return values.loops != 0;
    }

private:
    std::atomic<uint32_t> loops{0};
    std::atomic<uint32_t> failed_prepares{0};
    std::atomic<uint32_t> failed_sends{0};
    std::atomic<uint32_t> sequences{0};
};
