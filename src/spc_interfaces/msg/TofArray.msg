uint8 STATUS_OK=0
uint8 STATUS_INVALID=1
uint8 STATUS_STALE=2
uint8 STATUS_STUCK=3
uint8 STATUS_OUT_OF_WINDOW=4

std_msgs/Header header
uint64[4] acq_monotonic_ns
uint32[4] channel_seq
uint16[4] range_mm
uint8[4] status
bool all_downward_valid
