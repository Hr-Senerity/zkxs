uint8 LOCKED=0
uint8 WAITING_FOR_STOP=1
uint8 WAITING_FOR_COMMAND=2
uint8 DRIVING=3

builtin_interfaces/Time stamp
uint8 state
# Highest accepted epoch. The executor must issue a higher epoch for a new grant.
uint64 lease_epoch
uint8 source
bool estop_latched
uint64 estop_generation
bool estop_active
bool app_soft_estop_active
bool drive_healthy
bool health_fresh
bool standstill_confirmed
string reason
# Local steady clock, cleared irrevocably on a competing source or invalid drive.
int64 continue_until_ns
uint64 soft_generation
string continue_request_id
