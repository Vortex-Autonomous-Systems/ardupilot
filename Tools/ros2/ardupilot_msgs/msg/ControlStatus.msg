# Companion control status (companion interface version 6, DDS_IF_VER).
#
# The flight mode is the authority. The companion flies the vehicle (it is
# "in control") while the vehicle is armed, in GUIDED or in a companion
# segment of a mission (NAV_GUIDED_ENABLE), the pilot's RC cut-off is off,
# a fence that limits the distance is on (a circle or an inclusion zone, with
# a FENCE_ACTION that acts), and the companion was not lost (DDS_LOSS_ACT).
# The station or the pilot
# gives control with a choice of GUIDED and takes it back with a choice of
# a different mode. A guided target of the station or of a script (a "go to",
# a take-off, a pause) also ends the control: in a segment until the segment
# ends, else until a person selects GUIDED, also when GUIDED is the mode now.

std_msgs/Header header

bool in_control # the companion flies the vehicle now
bool rc_cutoff # true while the pilot's RC cut-off switch locks the companion out
uint8 mode # the flight mode number of the vehicle
bool segment # a companion segment of a mission runs (NAV_GUIDED_ENABLE in AUTO)

uint8 REASON_NONE = 0
uint8 REASON_PILOT_MODE_CHANGE = 1 # the pilot or the station selected a different mode
uint8 REASON_CUT_OFF = 2 # the pilot's RC cut-off switch came on
uint8 REASON_LINK_LOST = 3 # the DDS link stopped: the vehicle did DDS_LOSS_ACT
uint8 REASON_HEARTBEAT_LOST = 4 # the companion heartbeat stopped: the vehicle did DDS_LOSS_ACT
uint8 REASON_SETPOINT_TIMEOUT = 5 # a streaming setpoint went stale: the vehicle holds, the companion stays in control
uint8 REASON_DISARMED = 6 # the vehicle disarmed
uint8 REASON_FAILSAFE = 7 # a failsafe of the vehicle selected a mode
uint8 REASON_COMPANION_MODE_CHANGE = 8 # the companion selected a different mode (land, return)
uint8 REASON_SEGMENT_END = 9 # the companion segment of the mission ended
uint8 REASON_OTHER_MODE_CHANGE = 10 # the autopilot or a script selected a different mode
uint8 REASON_FENCE_OFF = 11 # no fence that limits the distance is on. Also when only this refused the control
uint8 REASON_OTHER_TARGET = 12 # the station or a script gave a guided target. Also when the companion had no control in GUIDED
uint8 reason # why the companion last lost control, or the last setpoint timeout

uint8 SETPOINT_NONE = 0
uint8 SETPOINT_VELOCITY = 1
uint8 SETPOINT_GLOBAL_POSITION = 2
uint8 SETPOINT_LOCAL_POSITION = 3
uint8 SETPOINT_TRAJECTORY = 4
uint8 SETPOINT_ACCELERATION = 5
uint8 SETPOINT_ATTITUDE = 6
uint8 SETPOINT_BODY_RATE = 7
uint8 SETPOINT_AIRSPEED = 8
uint8 setpoint_type # the last setpoint the vehicle accepted

uint8 RESULT_ACCEPTED = 0
uint8 RESULT_CUT_OFF = 1 # the pilot's RC cut-off switch is on
uint8 RESULT_NOT_READY = 2 # not in control: not armed, not in GUIDED or its segment, a target of the station, a script item, no fence, or the companion was lost
uint8 RESULT_INVALID = 3 # non-finite, out of range or malformed
uint8 RESULT_UNSUPPORTED = 4 # not supported by this vehicle
uint8 RESULT_DENIED = 5 # the vehicle refused (for example the arm, or a mode that is not a safety mode in flight)
uint8 last_result # result of the most recent command or setpoint

bool heartbeat_seen # true once a heartbeat has been received since boot

uint32 AGE_NONE = 4294967295
uint32 setpoint_age_ms # time since the last accepted setpoint, AGE_NONE if there has been none
uint32 heartbeat_age_ms # time since the last heartbeat, AGE_NONE if there has been none

uint32 accepted_count # setpoints accepted since boot
uint32 rejected_count # commands and setpoints refused since boot
uint16 change_count # increments at each change of in_control, rc_cutoff, mode, segment or reason

uint16 setpoint_timeout_ms # DDS_SP_TIMEOUT
uint16 heartbeat_timeout_ms # DDS_HB_TIMEOUT
uint8 loss_action # DDS_LOSS_ACT

uint8 TARGET_NONE = 0 # no target of a source: the vehicle holds by itself, or it has a different mode
uint8 TARGET_COMPANION = 1
uint8 TARGET_OTHER = 2 # the station or a script. It stays after a person gives the control back, until the first setpoint
uint8 target_owner # who gave the target that the vehicle has now. A change does not increment change_count

uint32 segment_limit_ms # the time limit of the segment that runs, from its start, 0 for no limit. Valid only while segment is true
uint32 boot_id # never 0. A different value shows that the autopilot started again. The value has no other meaning
