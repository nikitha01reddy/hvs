std_msgs/Header header
bool link_ok
float64 last_rx_age           # seconds since last valid operator frame
uint32 rx_frames
uint32 tx_frames
uint32 crc_errors
int16 last_rssi               # dBm if module reports it, 0 otherwise
