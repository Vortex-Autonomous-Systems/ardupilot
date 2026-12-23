# Proof of life from the companion computer.
#
# While the companion is in control (the vehicle is armed in GUIDED or in a
# companion segment of a mission) it must publish this message more often
# than DDS_HB_TIMEOUT. If it stops, the vehicle carries out the action
# selected by DDS_LOSS_ACT. The next heartbeat ends the state "companion
# lost".

# The autopilot counts a heartbeat only if counter is not the counter of
# the last counted heartbeat.

uint32 counter # incremented by the companion on every message
