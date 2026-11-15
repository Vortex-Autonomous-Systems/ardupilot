# Attitude or body-rate setpoint for a vehicle under companion control in guided mode.
#
# This is a streaming setpoint: if it is not refreshed within DDS_SP_TIMEOUT
# the vehicle stops and holds.

std_msgs/Header header

uint8 FRAME_NED_FRD = 1 # earth frame north-east-down, body frame forward-right-down
uint8 FRAME_ENU_FLU = 2 # earth frame east-north-up, body frame forward-left-up
uint8 frame

# Rotation from the earth frame to the body frame. Ignored when use_body_rates is true.
geometry_msgs/Quaternion orientation

# Body-frame angular rates [rad/s]. Used as feedforward with an attitude
# target, or as the target when use_body_rates is true.
geometry_msgs/Vector3 body_rates

# True to control body rates instead of attitude.
bool use_body_rates

# True to command collective thrust, false to command a climb rate.
bool use_thrust

float32 thrust # normalised collective thrust, 0 to 1
float32 climb_rate # [m/s], positive up
