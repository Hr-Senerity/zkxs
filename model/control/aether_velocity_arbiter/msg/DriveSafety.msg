builtin_interfaces/Time stamp
bool healthy
bool emergency_stop
# Derived from fresh wheel feedback for both tracks, never from a zero command.
bool standstill
# Required for board feedback. Missing or false cannot establish readiness or standstill.
bool board_feedback
bool board_online
bool state_fresh
bool standstill_valid
bool mode_valid
bool automatic_mode
# Explicit STATE bit 3. Valid only with mode_valid, mutually exclusive with automatic_mode.
bool parking_mode
bool remote_estop_valid
bool remote_estop
bool body_estop_config_known
bool body_estop_configured
bool body_estop_valid
bool body_estop
# Current chassis fault evidence from the same accepted STATE sample.
bool chassis_fault_valid
bool chassis_fault
# Static capability snapshot, valid only while this feedback is fresh.
uint64 driver_instance
string chassis_type
string[] control_modes
