# Raw wheel/base telemetry decoded from the Arduino low-level controller.
std_msgs/Header header
int32[4] encoder_ticks        # cumulative ticks FL, FR, RL, RR
float32[4] wheel_speed_tps    # measured ticks/second FL, FR, RL, RR
int16[4] pwm                  # applied PWM (-255..255)
float32 battery_voltage       # volts
float32[3] ultrasonic_m       # left, centre, right range in metres (0 = invalid)
bool estop_physical           # hardware E-stop circuit asserted
bool estop_software           # firmware software E-stop latched
bool motors_enabled
bool pump_on
bool watchdog_tripped
uint8 fault_flags             # bitfield, see hvs_motor_driver.protocol.FAULT_*
