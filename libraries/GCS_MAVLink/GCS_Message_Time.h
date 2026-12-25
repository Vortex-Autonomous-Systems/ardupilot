#pragma once

#include "GCS_MAVLink.h"

#include <stddef.h>
#include <string.h>

/*
  Vortex: the field time_usec of a message, read with a copy. The function
  mavlink_msg_..._get_time_usec() reads 8 bytes at their address in the message.
  mavlink_message_t is a packed structure: it can have each address, and on some
  processors a read of 8 bytes at an address that is not aligned stops the
  program.

  Only for messages that start with time_usec: add an assertion for each one.
 */
static inline uint64_t mavlink_message_time_usec(const mavlink_message_t &msg)
{
    static_assert(offsetof(mavlink_obstacle_distance_t, time_usec) == 0, "OBSTACLE_DISTANCE starts with time_usec");
    static_assert(offsetof(mavlink_trajectory_representation_waypoints_t, time_usec) == 0, "TRAJECTORY_REPRESENTATION_WAYPOINTS starts with time_usec");
    uint64_t time_usec;
    memcpy(&time_usec, _MAV_PAYLOAD(&msg), sizeof(time_usec));
    return time_usec;
}
