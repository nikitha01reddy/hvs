# Aggregated safety state. gate_level gates motion and actuators.
std_msgs/Header header
uint8 GATE_OK=0
uint8 GATE_SLOW=1
uint8 GATE_STOP=2
uint8 GATE_ESTOP=3
uint8 gate_level
bool estop_physical
bool estop_software
bool comm_ok                  # operator link alive
bool base_link_ok             # Pi<->Arduino serial alive
bool lidar_ok
bool imu_ok
bool battery_ok
float32 battery_voltage
uint8 fault_flags
bool manual_reset_required
string[] active_faults
