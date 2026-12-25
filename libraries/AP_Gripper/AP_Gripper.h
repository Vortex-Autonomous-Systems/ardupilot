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

#pragma once

#include "AP_Gripper_config.h"

#if AP_GRIPPER_ENABLED

#include <AP_Param/AP_Param.h>
#include "AP_Gripper_Mission.h"
#include "AP_Gripper_Record.h"

class AP_Gripper_Backend;

class AP_Gripper {
public:
    AP_Gripper();

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Gripper);

    static AP_Gripper *get_singleton();
    static AP_Gripper *_singleton;

    // indicate whether this module is enabled or not
    bool enabled() const { return _enabled; }

    // initialise the gripper
    void init();

    // Vortex: who gives the command, for VX_GRIP
    using Source = AP_Gripper_Record::Source;

    // grab - move the servo to the grab position
    void grab(Source source);

    // release - move the servo output to the release position
    void release(Source source);

#if AP_GRIPPER_RECORD_ENABLED
    // Vortex: the last change of the state, with its source. Use it in the main thread
    const AP_Gripper_Record &get_record() const { return record; }
#endif

    // released - returns true if currently in released position
    bool released() const;

    // grabbed - returns true if currently in grabbed position
    bool grabbed() const;

    // update - should be called at at least 10hz
    void update();

    // valid - returns true if we have a gripper and it should work
    bool valid() const;

    // Vortex F-21 (GR-1): returns true if a release is complete only when
    // a payload board confirms it (GRIP_TYPE 3). A release can then fail:
    // the board refuses it, or it does not answer, or it has no link.
    // This is true also while valid() is false (no link to the board)
    bool release_needs_confirmation() const;

    // Vortex: a release or a grab of the mission item DO_GRIPPER. The result gives the text of the item. A
    // payload board gives its answer later: a failure then has a warning
    AP_Gripper_Mission::Start mission_command(bool do_release);

#if AP_GRIPPER_MAVLINK_ENABLED
    // Vortex: true if the gripper is on and it is a payload board on MAVLink
    // (GRIP_TYPE 3). It reads the parameters, so it is also true before the
    // reboot that starts the board
    bool mavlink_type_selected() const { return enabled() && config.type.get() == 3; }

    // Vortex F-9: a COMMAND_ACK that this vehicle received on a MAVLink
    // channel
    void handle_command_ack(uint16_t command, uint8_t result, uint8_t sysid, uint8_t compid, uint8_t channel);

    // Vortex F-9: a grab or release (GRIPPER_ACTIONS) from a MAVLink
    // requester (MAV_CMD_DO_GRIPPER). Returns the MAV_RESULT of the
    // requester's first COMMAND_ACK, and sets result_param2 for it
    uint8_t command_from(uint8_t action, uint8_t channel, uint8_t sysid, uint8_t compid, uint8_t &result_param2, Source source);
#endif

    static const struct AP_Param::GroupInfo        var_info[];

    // parameters
    AP_Int8     _enabled;               // grabber enable/disable

    typedef enum {
        STATE_NEUTRAL,
        STATE_GRABBING,
        STATE_RELEASING,
        STATE_GRABBED,
        STATE_RELEASED,
    }  gripper_state;

    struct Backend_Config {
        AP_Int8     type;                  // grabber type (e.g. EPM or servo)
        AP_Int16    grab_pwm;              // PWM value sent to Gripper to initiate grabbing the cargo
        AP_Int16    release_pwm;           // PWM value sent to Gripper to release the cargo
        AP_Int16    neutral_pwm;           // PWM value sent to gripper when not grabbing or releasing
        AP_Int8     regrab_interval;       // Time in seconds that EPM gripper will regrab the cargo to ensure grip has not weakened
        AP_Float    autoclose_time;        // Automatic close time (in seconds)
        AP_Int16    uavcan_hardpoint_id;
        AP_Int16    mav_compid;            // Vortex F-9: component id of a MAVLink payload board

        gripper_state state = STATE_NEUTRAL;
    } config;

private:

    AP_Gripper_Backend *backend;

    // Vortex: keep the change of the state since before, if there is one
#if AP_GRIPPER_RECORD_ENABLED
    void note_command(gripper_state before, Source source) NOINLINE;
    void note_progress(gripper_state before);
    AP_Gripper_Record record;
#else
    void note_command(gripper_state before, Source source) {}
    void note_progress(gripper_state before) {}
#endif
};

namespace AP {
    AP_Gripper &gripper();
};

#endif  // AP_GRIPPER_ENABLED
