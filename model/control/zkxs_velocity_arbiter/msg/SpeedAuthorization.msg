uint8 NONE=0
uint8 NAVIGATION=1
uint8 VISION=2
uint8 TELEOP=3

builtin_interfaces/Time stamp
uint64 lease_epoch
uint8 source
# The task executor confirms the previous source has stopped producing commands,
# including cancellation and termination of any old Nav2 goal and recovery.
bool handoff_complete
# Nonzero only to continue an existing navigation Goal after a confirmed short stop.
uint64 continue_estop_generation
