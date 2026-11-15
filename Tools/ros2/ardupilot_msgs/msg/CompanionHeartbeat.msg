# Proof of life from the companion computer.
#
# While the companion holds control authority it must publish this message
# more often than DDS_HB_TIMEOUT. If it stops, the autopilot takes authority
# away and carries out the action selected by DDS_LOSS_ACT.

uint32 counter # incremented by the companion on every message
