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

#include <AP_Gripper/AP_Gripper.h>

#if AP_GRIPPER_ENABLED

class AP_Gripper_Backend {
public:
    AP_Gripper_Backend(struct AP_Gripper::Backend_Config &_config) :
        config(_config) { }

    // initialise the gripper backend
    void init();

    // update - should be called at at least 10hz
    void update();

    // grab - move the servo to the grab position
    virtual void grab() = 0;

    // release - move the servo output to the release position
    virtual void release() = 0;

    // valid - returns true if the backend should be working
    virtual bool valid() const { return true; };

    // released - returns true if currently in released position
    virtual bool released() const = 0;

    // grabbed - returns true if currently in grabbed position
    virtual bool grabbed() const = 0;

    // type-specific initialisations:
    virtual void init_gripper() = 0;

    // type-specific periodic updates:
    virtual void update_gripper() { };

    // Vortex F-21 (GR-5): false if GRIP_AUTOCLOSE must have no effect
    // for this type. A backend that acts only on a request, and never by
    // itself, returns false
    virtual bool autoclose_allowed() const { return true; }

    // Vortex F-21 (GR-1): true if a release is complete only when a
    // board confirms it, so that a release can fail (a refusal, or no
    // answer). The other types have no such failure
    virtual bool release_needs_confirmation() const { return false; }

    // Vortex: a release or a grab of the mission item DO_GRIPPER. This default is for a type with no confirmation
    virtual AP_Gripper_Mission::Start mission_command(bool do_release);

#if AP_GRIPPER_MAVLINK_ENABLED
    // Vortex F-9: a COMMAND_ACK that this vehicle received on a MAVLink
    // channel
    virtual void handle_command_ack(uint16_t command, uint8_t result, uint8_t sysid, uint8_t compid, uint8_t channel) { }

    // Vortex F-9: a grab or release (GRIPPER_ACTIONS) from a MAVLink
    // requester on a channel. Returns the MAV_RESULT of the requester's
    // first COMMAND_ACK; result_param2 is set for it. This default grabs
    // or releases and returns ACCEPTED, as before F-9
    virtual uint8_t command_from(uint8_t action, uint8_t channel, uint8_t sysid, uint8_t compid, uint8_t &result_param2);
#endif

protected:

    uint32_t _last_grab_or_release; // ms; time last grab or release happened

    struct AP_Gripper::Backend_Config &config;
};

#endif  // AP_GRIPPER_ENABLED
