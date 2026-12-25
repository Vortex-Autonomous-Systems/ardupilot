/*
  Vortex: the checksum of the active fence (VX_FSUM, GCS_Companion.cpp). A
  station calculates the same number from its own fence, and so it knows that the
  vehicle has this fence and not a different one with the same number of points.

  The rule is a contract: the interface autopilot-mavlink-profile. The developer
  guide has it with examples (docs/vortex, section 3.9). Do not change the
  sequence of the bytes. A new rule needs a new FORMAT.

  The checksum is the CRC-32 of zlib and Ethernet: the polynomial 0x04C11DB7
  (reflected 0xEDB88320), the start 0xFFFFFFFF, and the result inverted. Each
  number has its low byte first. A float is the 32 bits of IEEE 754, as in
  PARAM_VALUE and MISSION_ITEM_INT.

  1. settings(): FORMAT, the types that are on, the margins, and the limits of
     each type that is on.
  2. With the polygon type on: each item of the stored fence in its sequence,
     with point() or circle() or polygon() and its points.

  The class uses only its arguments, so that a unit test can prove it.
 */
#pragma once

#include <stdint.h>
#include <string.h>
#include <AP_Math/crc.h>

class AC_Fence_Sum
{
public:
    static constexpr uint8_t FORMAT = 1;

    // the fence types: the numbers of AC_FENCE_TYPE_*
    static constexpr uint8_t ALT_MAX = 1;
    static constexpr uint8_t CIRCLE = 2;
    static constexpr uint8_t POLYGON = 4;
    static constexpr uint8_t ALT_MIN = 8;

    // the items: the numbers of MAV_CMD_NAV_FENCE_*
    enum class Item : uint16_t {
        RETURN_POINT = 5000,
        POLYGON_INCLUSION = 5001,
        POLYGON_EXCLUSION = 5002,
        CIRCLE_INCLUSION = 5003,
        CIRCLE_EXCLUSION = 5004,
    };

    struct Settings {
        uint8_t types;              // the types that are on
        float margin_m;             // FENCE_MARGIN
        float margin_xy_m;          // FENCE_MARGIN_XY
        float alt_max_m;            // FENCE_ALT_MAX
        uint8_t alt_max_frame;      // FENCE_ALT_MAX_TP
        float radius_m;             // FENCE_RADIUS
        float alt_min_m;            // FENCE_ALT_MIN
        uint8_t alt_min_frame;      // FENCE_ALT_MIN_TP
        bool inclusion_union;       // FENCE_OPTIONS bit 1
    };

    // the first part. A limit of a type that is off is not in it
    void settings(const Settings &s)
    {
        add_uint8(FORMAT);
        add_uint8(s.types);
        add_float(s.margin_m);
        add_float(s.margin_xy_m);
        if (s.types & ALT_MAX) {
            add_float(s.alt_max_m);
            add_uint8(s.alt_max_frame);
        }
        if (s.types & CIRCLE) {
            add_float(s.radius_m);
        }
        if (s.types & ALT_MIN) {
            add_float(s.alt_min_m);
            add_uint8(s.alt_min_frame);
        }
        if (s.types & POLYGON) {
            add_uint8(s.inclusion_union ? 1 : 0);
        }
    }

    // the start of a polygon. Its points follow with vertex()
    void polygon(Item item, uint8_t count)
    {
        add_uint16(uint16_t(item));
        add_uint8(count);
    }

    // in 1e-7 degrees
    void vertex(int32_t lat, int32_t lng)
    {
        add_uint32(uint32_t(lat));
        add_uint32(uint32_t(lng));
    }

    void circle(Item item, int32_t lat, int32_t lng, float radius_m)
    {
        add_uint16(uint16_t(item));
        vertex(lat, lng);
        add_float(radius_m);
    }

    void return_point(int32_t lat, int32_t lng)
    {
        add_uint16(uint16_t(Item::RETURN_POINT));
        vertex(lat, lng);
    }

    // The state of the calculation. Two fences with the same state after
    // settings() and the same items have the same checksum
    uint32_t state() const { return crc; }

    // The checksum as VX_FSUM sends it. Bit 31 is 0, as in each VX_ value. The
    // value is never 0: a 0 tells that there is no fence, or that an upload runs
    int32_t value() const
    {
        const uint32_t sum = ~crc & 0x7FFFFFFFU;
        return sum == 0 ? 1 : int32_t(sum);
    }

private:
    void add_uint8(uint8_t v) { crc = crc_crc32(crc, &v, 1); }
    void add_uint16(uint16_t v)
    {
        const uint8_t bytes[] { uint8_t(v), uint8_t(v >> 8) };
        crc = crc_crc32(crc, bytes, sizeof(bytes));
    }
    void add_uint32(uint32_t v)
    {
        const uint8_t bytes[] { uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24) };
        crc = crc_crc32(crc, bytes, sizeof(bytes));
    }
    void add_float(float v)
    {
        uint32_t bits;
        static_assert(sizeof(bits) == sizeof(v), "a float must have 32 bits");
        memcpy(&bits, &v, sizeof(bits));
        // -0 is equal to 0
        add_uint32(bits == 0x80000000U ? 0 : bits);
    }

    uint32_t crc = 0xFFFFFFFFU;
};
