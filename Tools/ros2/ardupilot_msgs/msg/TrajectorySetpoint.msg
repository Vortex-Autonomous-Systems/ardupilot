# Trajectory setpoint for a vehicle under companion control in guided mode.
#
# Any combination of position, velocity and acceleration may be commanded.
# A group is not commanded when all three of its values are NaN. A group with
# one or two NaN values is refused. At least one group must be commanded.
#
# Position alone is a go-to target and does not need to be repeated.
# Any setpoint that commands velocity or acceleration must be streamed:
# if it is not refreshed within DDS_SP_TIMEOUT the vehicle stops and holds.

std_msgs/Header header

uint8 FRAME_LOCAL_NED = 1 # x north, y east, z down, relative to the EKF origin
uint8 FRAME_LOCAL_ENU = 2 # x east, y north, z up, relative to the EKF origin
uint8 frame

geometry_msgs/Vector3 position # [m]
geometry_msgs/Vector3 velocity # [m/s]
geometry_msgs/Vector3 acceleration # [m/s/s]

# Heading, NaN when not commanded.
# FRAME_LOCAL_NED: clockwise from north. FRAME_LOCAL_ENU: counter-clockwise from east.
float32 yaw # [rad]
float32 yaw_rate # [rad/s]
