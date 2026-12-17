uint8 SOURCE_NONE=0
uint8 SOURCE_CONTROL=1
uint8 SOURCE_DOCKING=2
uint8 SOURCE_SAFETY_STOP=3

std_msgs/Header header
uint64 session_id
uint64 seq
uint64 stamp_monotonic_ns
uint32 ttl_ms
uint8 source
float32 linear_x_mps
float32 angular_z_rps
int16 left_code
int16 right_code
bool roller_enable
bool emergency_stop
