#ifndef HVS_CONFIG_H
#define HVS_CONFIG_H

// =====================================================================
// HVS-Bot low-level controller configuration — Arduino Mega 2560
// Edit this file to match the physical wiring before flashing.
// Motor index convention everywhere: 0=FL, 1=FR, 2=RL, 3=RR
// =====================================================================

// ---------------- Serial link to Raspberry Pi ------------------------
// Default: USB (Serial, /dev/ttyACM0 on the Pi). Set HOST_USE_SERIAL1 to 1
// to use Mega Serial1 (TX1=18? NO — Serial1 is pins 18/19 which clash with
// encoder interrupts; Serial2 pins 16/17 are used instead) through the
// 3.3V<->5V bi-directional level converter from the BOM (item 48).
#define HOST_USE_SERIAL1 0
#if HOST_USE_SERIAL1
  #define HOST_SERIAL Serial2   // Mega pins 16(TX2)/17(RX2) via level shifter
#else
  #define HOST_SERIAL Serial    // USB
#endif
#define HOST_BAUD 115200UL

// ---------------- Encoders (hall effect, quadrature A/B) -------------
// PG36M555-50.9K ME-37 encoder (7 PPR motor shaft, 50.9:1 gearbox).
// Channel A must be on external-interrupt-capable pins of the Mega:
// pins 2, 3, 18, 19, 20, 21. Channel B on any digital pin (read in ISR
// for direction). ENC_TICKS are counted on the RISING edge of A only
// => ~356.3 counts/rev at the output wheel shaft.
static const uint8_t ENC_A_PIN[4] = {2, 3, 18, 19};    // FL, FR, RL, RR
static const uint8_t ENC_B_PIN[4] = {22, 23, 24, 25};  // FL, FR, RL, RR
// Set a bit to 1 to invert the counting direction of that encoder
// (bit0=FL ... bit3=RR). Adjust after the encoder direction test
// (docs/VALIDATION.md, test E1).
#define ENC_INVERT_MASK 0b0110   // right-side motors mirrored by default

// ---------------- SmartElex 30D dual motor drivers -------------------
// 2x SmartElex 30D dual-channel drivers (4 channels total: FL, FR, RL, RR).
// Set SmartElex 30D DIP switches to PWM Independent (Sign-Magnitude) mode:
// each channel uses 1 PWM pin + 1 DIR pin (no separate EN or dual-PWM pins).
// Mega hardware PWM pins (avoiding Timer0 pin 4 & encoder pins 2,3,18,19):
// 5 (Timer3A), 6 (Timer4A), 7 (Timer4B), 8 (Timer4C).
static const uint8_t MOTOR_PWM[4] = {5, 6, 7, 8};       // FL, FR, RL, RR
static const uint8_t MOTOR_DIR[4] = {26, 27, 28, 29};   // FL, FR, RL, RR
// Set bit to 1 to invert the drive direction of a motor so that a
// positive command drives the robot forward on every wheel.
#define MOTOR_INVERT_MASK 0b0110
// Optional external current-sense ADC pins (255 = disabled).
static const uint8_t MOTOR_IS_PIN[4] = {255, 255, 255, 255};
#define CURRENT_SENSE_A_PER_COUNT 0.0423f
#define DEFAULT_CURRENT_LIMIT_A   0.0f    // 0 disables overcurrent fault

// ---------------- Ultrasonic sensors (JSN-SR04T style) ----------------
// 0=left, 1=centre, 2=right. Set bitmask to match connected sensors
// (e.g. 0b010 for 1 centre sensor, 0b111 for all 3, 0b000 if none).
#define US_ENABLED_MASK   0b010
static const uint8_t US_TRIG_PIN[3] = {34, 36, 38};
static const uint8_t US_ECHO_PIN[3] = {35, 37, 39};
#define US_MAX_RANGE_MM   4500
#define US_ECHO_TIMEOUT_US 30000UL  // ~5 m round trip
#define US_CYCLE_MS       40        // one sensor measured per cycle

// ---------------- Pump relay ------------------------------------------
// BOM item 49 is a common 5V dual-channel opto relay module: ACTIVE LOW.
#define PUMP_RELAY_PIN 40
#define PUMP_ACTIVE_HIGH 0          // set 1 for active-high relay boards
#define PUMP_MAX_ON_MS_DEFAULT 5000UL
#define PUMP_MAX_ON_MS_CEILING 15000UL

// ---------------- E-stop monitoring ------------------------------------
// The hardware E-stop interrupts motor power INDEPENDENTLY of this MCU
// (see docs/SAFETY.md). This input only *monitors* the E-stop circuit so
// software can latch a safe state and report it. Wire an auxiliary
// contact of the E-stop switch between this pin and GND.
// INPUT_PULLUP: LOW = E-stop pressed (fail-safe: open/broken wire = HIGH
// = not pressed is NOT fail-safe, therefore use the NC auxiliary contact
// so that a broken wire reads as "pressed").
#define ESTOP_MONITOR_PIN 42
#define ESTOP_ACTIVE_LOW 1

// ---------------- Battery monitoring -----------------------------------
// Divider: Vbat -- R1 (100k) --+-- R2 (10k) -- GND, tap to A0.
#define BATT_ADC_PIN A0
#define BATT_SCALE_DEFAULT ((100.0f + 10.0f) / 10.0f * 5.0f / 1023.0f)
// Pack is 12.8 V LiFePO4 24 Ah (BOM item 6): flat discharge curve, so
// 12.0 V ≈ low (~15-20% SoC), 11.5 V ≈ critical. Do not run it lower.
#define BATT_LOW_V_DEFAULT  12.0f
#define BATT_CRIT_V_DEFAULT 11.5f

// ---------------- Control loop ------------------------------------------
#define CONTROL_HZ 100
#define TELEMETRY_HZ 50
#define COMMAND_TIMEOUT_MS 500      // watchdog: no VEL/PING => stop
#define PID_KP_DEFAULT 0.60f        // output counts per (ticks/s) error
#define PID_KI_DEFAULT 2.50f
#define PID_KD_DEFAULT 0.00f
#define ACCEL_LIMIT_TPS2_DEFAULT 1500.0f // setpoint slew, ticks/s^2
// PG36M555-50.9K: 96 RPM (1.6 rev/s) * 50.9 gearbox * 7 PPR (rising edge A)
// ~ 356.3 ticks/rev => ~570 ticks/s at full speed. Recalibrate per
// HARDWARE_SETUP.md after measuring ticks_per_rev with calibrate_odometry.py.
#define MAX_SPEED_TPS 600
#define STALL_PWM_MIN 100           // |pwm| above which stall is checked
#define STALL_SPEED_TPS 10          // |speed| below which it counts
#define STALL_TIME_MS 1000

#define STATUS_LED_PIN 13

#endif // HVS_CONFIG_H
