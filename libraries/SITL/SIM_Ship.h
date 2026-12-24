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
  simulate ship takeoff and landing
*/

#pragma once

#include "SIM_config.h"

#if AP_SIM_SHIP_ENABLED

#include <AP_HAL/utility/Socket_native.h>
#include <AP_Math/AP_Math.h>
#include <AP_Common/Location.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

namespace SITL {

/*
  a class for individual simulated vehicles
*/

class ShipSim;
class Ship {
    friend class ShipSim;

private:
    void update(float delta_t);
    
    Vector2f position;
    float heading_deg;
    float yaw_rate;
    float speed;
    ShipSim *sim;
};
        
class ShipSim {
public:
    friend class Ship;
    ShipSim();
    void update(void);

    static const struct AP_Param::GroupInfo var_info[];

    /*
      get a ground speed adjustment for a landed vehicle based on
      whether it is on a ship
     */
    Vector2f get_ground_speed_adjustment(const Location &loc, float &yaw_rate);

    bool get_location(Location &loc) const;

    /*
      Vortex: the deck can have a height, and it can go up and down. Without
      SIM_SHIP_DHGT and SIM_SHIP_HEAVE all values are 0
     */
    struct Deck {
        float height_m;         // above the ground at home
        float vel_up_ms;
        float accel_up_mss;
    };

    // move the deck to the end of a physics step
    void update_deck(float dt);

    // returns false if there is no deck with a height or a movement below loc
    bool get_deck(const Location &loc, Deck &d) const;

    // height_m: the vehicle above the deck
    void log_deck(float height_m, bool contact);

private:

    // A new value of a parameter comes in 10 s, so that a vehicle on the deck
    // gets no step of its position or velocity
    class Ramp {
    public:
        void update(float target, float dt);
        float value = 0.0f;
        float rate = 0.0f;
        float accel = 0.0f;
    private:
        static constexpr float TIME_S = 10.0f;
        bool active = false;
        float from = 0.0f;
        float to = 0.0f;
        float time_s = 0.0f;
    };

    AP_Int8 enable;
    AP_Float speed;
    AP_Float path_size;
    AP_Float deck_size;
    AP_Int8 sys_id;
    AP_Vector3f offset;
    AP_Float deck_height;
    AP_Float heave;
    AP_Float heave_period;

    Ramp height_ramp;
    Ramp heave_ramp;
    Ramp heave_freq_ramp;
    float heave_phase = 0.0f;
    Deck deck {};
    uint32_t last_deck_log_ms = 0;
    bool last_deck_contact = false;

    Location home;
    const char *target_address = "127.0.0.1";
    const uint16_t target_port = 5762;

    bool initialised;
    Ship ship;
    uint32_t last_update_us;

    // reporting period in ms
    const float reporting_period_ms = 200;
    uint32_t last_report_ms;
    uint32_t last_heartbeat_ms;

    SocketAPM_native mav_socket { false };
    bool mavlink_connected;
    mavlink_status_t mav_status;

    void send_report(void);
};

}  // namespace SITL

#endif  // AP_SIM_SHIP_ENABLED
