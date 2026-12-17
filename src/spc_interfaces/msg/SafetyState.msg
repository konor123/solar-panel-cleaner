uint8 MODE_VENDOR=0
uint8 MODE_SHADOW=1
uint8 MODE_AUTONOMY=2

uint8 STATE_DISARMED=0
uint8 STATE_SELF_TEST=1
uint8 STATE_ARMED=2
uint8 STATE_FAULT_LATCHED=3

std_msgs/Header header
uint8 mode
uint8 state
bool is_live_snapshot
bool motion_allowed
bool roller_allowed
bool reverse_allowed
uint64 session_id
uint32 first_fault_code
string first_fault_reason
uint64 monotonic_ns
