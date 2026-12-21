# Companion control authority and watchdog status.

std_msgs/Header header

uint8 AUTHORITY_RELEASED = 0 # companion commands are refused
uint8 AUTHORITY_ACTIVE = 1 # the companion has authority
uint8 AUTHORITY_HOLD = 2 # the companion has authority, a streaming setpoint went stale and the vehicle is holding
uint8 authority

uint8 REASON_NONE = 0
uint8 REASON_GRANTED = 1
uint8 REASON_RELEASED_BY_COMPANION = 2
uint8 REASON_PILOT_MODE_CHANGE = 3
uint8 REASON_GCS_MODE_CHANGE = 4
uint8 REASON_FAILSAFE_MODE_CHANGE = 5
uint8 REASON_RC_CUTOFF = 6
uint8 REASON_GCS_OVERRIDE = 7
uint8 REASON_SETPOINT_TIMEOUT = 8
uint8 REASON_SETPOINT_RESUMED = 9
uint8 REASON_HEARTBEAT_TIMEOUT = 10
uint8 REASON_PILOT_DISARM = 11
uint8 REASON_GCS_DISARM = 12
uint8 REASON_AUTOPILOT_DISARM = 13 # a disarm that is not from the pilot, the station or the companion
uint8 REASON_BAD_DATA = 14 # too many invalid setpoints or commands (S-113)
uint8 REASON_LATCHED = 15 # in a service response only: the request was refused because a latch is set
uint8 REASON_PILOT_HAS_CONTROL = 16 # owner ruling S-112: the pilot or the station has control. A request waits for the handover
uint8 REASON_HANDOVER_GRANTED = 17 # owner ruling S-112: the station or the pilot selected GUIDED for the waiting request
uint8 reason # why the authority state last changed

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
uint8 RESULT_NO_AUTHORITY = 1 # the companion does not hold authority
uint8 RESULT_NOT_READY = 2 # the vehicle is not armed or not in guided mode
uint8 RESULT_INVALID = 3 # non-finite, out of range or malformed
uint8 RESULT_UNSUPPORTED = 4 # not supported by this vehicle
uint8 RESULT_DENIED = 5 # the vehicle refused
uint8 last_result # result of the most recent command or setpoint

bool rc_cutoff # true while the RC cut-off switch locks the companion out
bool heartbeat_seen # true once a heartbeat has been received since authority was granted

uint32 AGE_NONE = 4294967295
uint32 setpoint_age_ms # time since the last accepted setpoint, AGE_NONE if there has been none
uint32 heartbeat_age_ms # time since the last heartbeat, AGE_NONE if there has been none

uint32 accepted_count # setpoints accepted since boot
uint32 rejected_count # commands and setpoints refused since boot
uint16 change_count # increments at each change of the authority state, the latch, pilot_has_control or request_waiting

uint16 setpoint_timeout_ms # DDS_SP_TIMEOUT
uint16 heartbeat_timeout_ms # DDS_HB_TIMEOUT
uint8 loss_action # DDS_LOSS_ACT

# The trust latch. While it is not LATCH_NONE the companion gets no authority.
# LATCH_CRASH ends when a person arms the next flight, or at a reboot.
# Each other reason ends at the next disarm.
uint8 LATCH_NONE = 0
uint8 LATCH_HEARTBEAT_TIMEOUT = 1 # the companion heartbeat stopped while the vehicle was armed
uint8 LATCH_LINK_LOST = 2 # the DDS link stopped while the companion had authority and the vehicle was armed
uint8 LATCH_FAILSAFE = 3 # a failsafe action of the vehicle asked for a mode while the vehicle was armed
uint8 LATCH_CRASH = 4 # a crash-check disarm or a parachute release
uint8 LATCH_BAD_DATA = 5 # 10 invalid setpoints or commands in 5 s while the vehicle was armed (S-113)
uint8 latch_reason

# The session number of the last grant or of the waiting request, 0 if
# there was none. It is here for diagnosis. The companion must use the
# number from the ControlAuthority response, not this one.
uint32 session

# Owner ruling S-112. While the vehicle is armed, a mode selection of the
# pilot or of the station gives the state "pilot has control". In this
# state each request and each command of the companion that changes the
# mode or moves the vehicle is refused. A refused request waits: the
# station or the pilot selects GUIDED to grant it (REASON_HANDOVER_GRANTED).
# The state ends at the disarm, at a reboot or at the handover.
bool pilot_has_control
# A request of the companion waits for the handover. It ends when the
# companion releases, when its heartbeat stops, at a latch, at the RC
# cut-off, at the disarm, or 120 s after the request.
bool request_waiting
