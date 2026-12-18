/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  simulate serial VectorNav AHRS

  Usage example:
     SERIAL5_PROTOCOL = 36
     AHRS_EKF_TYPE = 11
     EAHRS_TYPE=1

     To simulate VN-300: sim_vehicle.py -D --console --map -A --serial5=sim:VectorNav
     To simulate VN-100: sim_vehicle.py -D --console --map -A --serial5=sim:VectorNav_VN100
*/

#pragma once

#include "SIM_Aircraft.h"

#include <SITL/SITL.h>
#include "SIM_SerialDevice.h"

namespace SITL {

class VectorNav : public SerialDevice {
public:
    enum class VNModel {
      VN100,
      VN300
    };

    // bad_data: also send CRC-valid INS packets with an invalid position
    // (--serialN=sim:VectorNav:baddata, VN-300 only)
    VectorNav(VNModel VN_Name, bool bad_data = false);

    // update state
    void update(void);

    VNModel model;

private:
    uint32_t last_imu_pkt_us;
    uint32_t last_ekf_pkt_us;
    uint32_t last_gnss_pkt_us;
    uint32_t last_ahrs_pkt_us;

    void send_imu_packet();
    // Position faults for the bad_data option. Each packet has a valid
    // CRC, so only the driver's value check can stop it. The order is
    // fixed, so a test run is deterministic.
    enum class BadData : uint8_t {
        NONE = 0,
        INS_LAT_QNAN,
        INS_LON_OUT_OF_RANGE,      // int32_t overflow at lon * 1e7
        INS_ALT_INF,
        GNSS_LAT_OUT_OF_RANGE,     // int32_t overflow at lat * 1e7
        GNSS_LON_QNAN,
        GNSS_ALT_NEG_INF,
        COUNT
    };

    void send_ins_ekf_packet(BadData bad = BadData::NONE);
    void send_ins_gnss_packet(BadData bad = BadData::NONE);
    // send the next bad packet in the fixed order
    void send_bad_packet();
    // put the fault of bad into lla (deg, deg, m)
    static void apply_bad_position(BadData bad, double lla[3]);

    const bool _bad_data;
    uint8_t _bad_index;
    uint32_t last_bad_pkt_us;

    void send_ahrs_packet(); // for VN-100

    void nmea_printf(const char *fmt, ...);
};

}
