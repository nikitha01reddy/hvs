// =====================================================================
// HVS-Bot low-level controller firmware — Arduino Mega 2560
//
// Responsibilities (see docs/SOFTWARE_ARCHITECTURE.md):
//   * 2x SmartElex 30D dual motor drive (DIR+PWM) with per-wheel PID
//   * Quadrature(A/B) hall encoder acquisition (4 wheels)
//   * Watchdog: stops motors if the host stops commanding
//   * E-stop circuit monitoring + latched safe state (manual reset)
//   * Ultrasonic acquisition (non-blocking state machine)
//   * Battery voltage monitoring
//   * Pump relay control with hard maximum on-time and interlocks
//   * Framed, CRC-checked serial protocol to the Raspberry Pi
//
// SAFETY NOTE: the physical E-stop must interrupt motor power through a
// hardware contactor/relay chain that does NOT depend on this MCU, the
// Raspberry Pi or any software (docs/SAFETY.md). This firmware only
// monitors the E-stop state and additionally forces outputs to zero.
// =====================================================================

#include <Arduino.h>
#include "config.h"
#include "protocol.h"
#include "pid.h"

// ------------------------------ State ---------------------------------
volatile int32_t enc_ticks[4] = {0, 0, 0, 0};
int32_t enc_last[4] = {0, 0, 0, 0};
float wheel_speed_tps[4] = {0, 0, 0, 0};   // filtered measurement
float setpoint_tps[4] = {0, 0, 0, 0};      // slew-limited, applied
float target_tps[4] = {0, 0, 0, 0};        // last commanded
int16_t pwm_out[4] = {0, 0, 0, 0};
Pid pid[4];

float cfg_kp = PID_KP_DEFAULT, cfg_ki = PID_KI_DEFAULT, cfg_kd = PID_KD_DEFAULT;
float cfg_accel = ACCEL_LIMIT_TPS2_DEFAULT;
float cfg_batt_scale = BATT_SCALE_DEFAULT;
float cfg_batt_low_v = BATT_LOW_V_DEFAULT;
float cfg_current_lim = DEFAULT_CURRENT_LIMIT_A;

float battery_v = 0.0f;
uint16_t us_mm[3] = {0, 0, 0};
uint32_t us_fail_count[3] = {0, 0, 0};

bool estop_physical = false;
bool estop_software = false;
bool watchdog_tripped = false;
bool reset_required = false;
uint8_t fault_flags = 0;

bool pump_on = false;
uint32_t pump_on_since = 0;
uint32_t pump_max_ms = PUMP_MAX_ON_MS_DEFAULT;

uint32_t last_cmd_ms = 0;          // watchdog feed time
uint32_t last_control_ms = 0;
uint32_t last_telem_ms = 0;
uint32_t last_batt_ms = 0;
uint32_t low_batt_since = 0;
uint32_t stall_since[4] = {0, 0, 0, 0};
uint8_t tx_seq = 0;

ProtoParser parser;

// --------------------------- Encoder ISRs -----------------------------
// Count on rising edge of A; direction from B. Invert per config mask.
static inline void enc_edge(uint8_t i) {
  bool b = digitalRead(ENC_B_PIN[i]);
  int8_t d = b ? -1 : 1;
  if (ENC_INVERT_MASK & (1 << i)) d = -d;
  enc_ticks[i] += d;
}
void isr_enc0() { enc_edge(0); }
void isr_enc1() { enc_edge(1); }
void isr_enc2() { enc_edge(2); }
void isr_enc3() { enc_edge(3); }

// --------------------------- Motor output -----------------------------
// SmartElex 30D in PWM Independent (Sign-Magnitude) mode:
//   DIR = HIGH for forward, LOW for reverse; PWM = 0..255 speed magnitude.
static void motor_write(uint8_t i, int16_t pwm) {
  if (MOTOR_INVERT_MASK & (1 << i)) pwm = -pwm;
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;
  if (pwm >= 0) {
    digitalWrite(MOTOR_DIR[i], HIGH);
    analogWrite(MOTOR_PWM[i], pwm);
  } else {
    digitalWrite(MOTOR_DIR[i], LOW);
    analogWrite(MOTOR_PWM[i], -pwm);
  }
}

static bool motors_allowed() {
  return !(estop_physical || estop_software || watchdog_tripped || reset_required);
}

static void motors_stop_all(bool hard) {
  (void)hard;
  for (uint8_t i = 0; i < 4; i++) {
    pwm_out[i] = 0;
    motor_write(i, 0);
    setpoint_tps[i] = 0;
    target_tps[i] = 0;
    pid[i].reset();
  }
}

static void motors_enable_outputs() {
  // SmartElex 30D has no separate EN pin; outputs are active when PWM > 0.
}

// ----------------------------- Pump -----------------------------------
static void pump_set(bool on) {
  pump_on = on;
  digitalWrite(PUMP_RELAY_PIN, (on == (bool)PUMP_ACTIVE_HIGH) ? HIGH : LOW);
  if (on) pump_on_since = millis();
}

static bool pump_allowed() {
  // Firmware-level interlocks. The ROS safety manager applies further
  // conditions (mode, spray zone, robot stationary) before commanding.
  if (!motors_allowed()) return false;          // any latched fault / estop
  if (fault_flags & FLT_LOW_BATT) return false; // battery too low
  // robot must be (near) stationary at the firmware level too
  for (uint8_t i = 0; i < 4; i++) {
    if (abs((int)wheel_speed_tps[i]) > STALL_SPEED_TPS) return false;
    if (setpoint_tps[i] != 0.0f) return false;
  }
  return true;
}

// ------------------------ Ultrasonic sensing --------------------------
// Non-blocking state machine: one sensor per US_CYCLE_MS.
// 0 idle -> trigger -> wait echo high -> time echo -> store.
struct UsState {
  uint8_t sensor = 0;
  uint8_t phase = 0;          // 0 idle, 1 wait-high, 2 wait-low
  uint32_t t_cycle = 0;
  uint32_t t_start_us = 0;
  uint32_t t_echo_us = 0;
} us;

static void ultrasonic_update() {
  if ((US_ENABLED_MASK & 0b111) == 0) {
    fault_flags &= ~FLT_ULTRASONIC;
    return;
  }
  uint32_t now = millis();
  switch (us.phase) {
    case 0:
      if (now - us.t_cycle >= US_CYCLE_MS) {
        us.t_cycle = now;
        while (!(US_ENABLED_MASK & (1 << us.sensor))) {
          us.sensor = (us.sensor + 1) % 3;
        }
        digitalWrite(US_TRIG_PIN[us.sensor], LOW);
        delayMicroseconds(4);
        digitalWrite(US_TRIG_PIN[us.sensor], HIGH);
        delayMicroseconds(12);
        digitalWrite(US_TRIG_PIN[us.sensor], LOW);
        us.t_start_us = micros();
        us.phase = 1;
      }
      break;
    case 1: // wait for echo to go high
      if (digitalRead(US_ECHO_PIN[us.sensor]) == HIGH) {
        us.t_echo_us = micros();
        us.phase = 2;
      } else if (micros() - us.t_start_us > US_ECHO_TIMEOUT_US) {
        us_mm[us.sensor] = 0;                   // invalid
        us_fail_count[us.sensor]++;
        us.sensor = (us.sensor + 1) % 3;
        us.phase = 0;
      }
      break;
    case 2: { // time the echo pulse
      if (digitalRead(US_ECHO_PIN[us.sensor]) == LOW) {
        uint32_t dt = micros() - us.t_echo_us;
        uint32_t mm = (uint32_t)(dt * 0.1715f);  // us * 343 m/s / 2
        if (mm > US_MAX_RANGE_MM) mm = 0;
        us_mm[us.sensor] = (uint16_t)mm;
        us_fail_count[us.sensor] = 0;
        us.sensor = (us.sensor + 1) % 3;
        us.phase = 0;
      } else if (micros() - us.t_echo_us > US_ECHO_TIMEOUT_US) {
        us_mm[us.sensor] = 0;
        us_fail_count[us.sensor]++;
        us.sensor = (us.sensor + 1) % 3;
        us.phase = 0;
      }
      break;
    }
  }
  // persistent failure on any enabled sensor -> fault flag (reported to host)
  bool us_fault = false;
  for (uint8_t i = 0; i < 3; i++) {
    if ((US_ENABLED_MASK & (1 << i)) && us_fail_count[i] > 50) us_fault = true;
  }
  if (us_fault) fault_flags |= FLT_ULTRASONIC; else fault_flags &= ~FLT_ULTRASONIC;
}

// --------------------------- Control loop ------------------------------
static void control_tick(float dt) {
  // measure speeds
  for (uint8_t i = 0; i < 4; i++) {
    noInterrupts();
    int32_t t = enc_ticks[i];
    interrupts();
    float tps = (t - enc_last[i]) / dt;
    enc_last[i] = t;
    wheel_speed_tps[i] = 0.7f * wheel_speed_tps[i] + 0.3f * tps; // LPF
  }

  if (!motors_allowed()) {
    motors_stop_all(true);
    return;
  }
  motors_enable_outputs();

  float max_step = cfg_accel * dt;
  for (uint8_t i = 0; i < 4; i++) {
    // slew-limit the setpoint (acceleration/deceleration limit)
    float d = target_tps[i] - setpoint_tps[i];
    if (d > max_step) d = max_step;
    if (d < -max_step) d = -max_step;
    setpoint_tps[i] += d;

    float out = pid[i].update(setpoint_tps[i], wheel_speed_tps[i], dt);
    if (setpoint_tps[i] == 0.0f && fabs(wheel_speed_tps[i]) < STALL_SPEED_TPS) {
      out = 0.0f; pid[i].reset();              // true zero at standstill
    }
    pwm_out[i] = (int16_t)out;
    motor_write(i, pwm_out[i]);

    // stall / fault detection
    uint32_t now = millis();
    bool stalled = abs(pwm_out[i]) > STALL_PWM_MIN &&
                   fabs(wheel_speed_tps[i]) < STALL_SPEED_TPS;
    if (stalled) {
      if (stall_since[i] == 0) stall_since[i] = now;
      else if (now - stall_since[i] > STALL_TIME_MS) {
        fault_flags |= (FLT_STALL_FL << i);
        reset_required = true;                  // manual reset required
        motors_stop_all(true);
      }
    } else {
      stall_since[i] = 0;
    }

    // optional overcurrent via BTS7960 IS pins
    if (MOTOR_IS_PIN[i] != 255 && cfg_current_lim > 0.0f) {
      float amps = analogRead(MOTOR_IS_PIN[i]) * CURRENT_SENSE_A_PER_COUNT;
      if (amps > cfg_current_lim) {
        fault_flags |= FLT_OVERCURR;
        reset_required = true;
        motors_stop_all(true);
      }
    }
  }
}

// --------------------------- Telemetry ---------------------------------
static void send_telemetry() {
  uint8_t p[42];
  for (uint8_t i = 0; i < 4; i++) {
    noInterrupts(); int32_t t = enc_ticks[i]; interrupts();
    wr_i32(p + i * 4, t);
  }
  for (uint8_t i = 0; i < 4; i++) wr_i16(p + 16 + i * 2, (int16_t)wheel_speed_tps[i]);
  for (uint8_t i = 0; i < 4; i++) wr_i16(p + 24 + i * 2, pwm_out[i]);
  wr_u16(p + 32, (uint16_t)(battery_v * 100.0f));
  for (uint8_t i = 0; i < 3; i++) wr_u16(p + 34 + i * 2, us_mm[i]);
  uint8_t st = 0;
  if (estop_physical)   st |= ST_ESTOP_PHYSICAL;
  if (estop_software)   st |= ST_ESTOP_SOFTWARE;
  if (motors_allowed()) st |= ST_MOTORS_ENABLED;
  if (pump_on)          st |= ST_PUMP_ON;
  if (watchdog_tripped) st |= ST_WATCHDOG;
  if (reset_required)   st |= ST_RESET_REQUIRED;
  p[40] = st;
  p[41] = fault_flags;
  proto_send(HOST_SERIAL, MSG_TELEMETRY, tx_seq++, p, sizeof(p));
}

static void send_ack(uint8_t msg_id, uint8_t seq, uint8_t result) {
  uint8_t p[3] = {msg_id, seq, result};
  proto_send(HOST_SERIAL, MSG_ACK, tx_seq++, p, 3);
}

// --------------------------- Command handling --------------------------
static void handle_frame() {
  const uint8_t id = parser.msg_id;
  const uint8_t *pl = parser.payload;
  switch (id) {
    case MSG_CMD_VEL: {
      if (parser.len != 4) { send_ack(id, parser.seq, ACK_BAD_PARAM); return; }
      int16_t l = rd_i16(pl), r = rd_i16(pl + 2);
      l = constrain(l, (int16_t)-MAX_SPEED_TPS, (int16_t)MAX_SPEED_TPS);
      r = constrain(r, (int16_t)-MAX_SPEED_TPS, (int16_t)MAX_SPEED_TPS);
      target_tps[0] = l; target_tps[2] = l;   // left:  FL, RL
      target_tps[1] = r; target_tps[3] = r;   // right: FR, RR
      last_cmd_ms = millis();
      if (watchdog_tripped && motors_allowed()) { /* unreachable */ }
      if (watchdog_tripped && !estop_physical && !estop_software && !reset_required) {
        watchdog_tripped = false;              // auto-recover on new command
      }
      break;                                   // no ACK: 20-50 Hz stream
    }
    case MSG_CMD_PING:
      last_cmd_ms = millis();
      if (watchdog_tripped && !estop_physical && !estop_software && !reset_required)
        watchdog_tripped = false;
      break;
    case MSG_CMD_PUMP: {
      if (parser.len != 3) { send_ack(id, parser.seq, ACK_BAD_PARAM); return; }
      bool en = pl[0] != 0;
      uint16_t ms = rd_u16(pl + 1);
      if (en) {
        if (!pump_allowed()) { send_ack(id, parser.seq, ACK_REJECTED); return; }
        pump_max_ms = (ms == 0) ? PUMP_MAX_ON_MS_DEFAULT
                                : min((uint32_t)ms, (uint32_t)PUMP_MAX_ON_MS_CEILING);
        pump_set(true);
      } else {
        pump_set(false);
      }
      send_ack(id, parser.seq, ACK_OK);
      break;
    }
    case MSG_CMD_ESTOP: {
      if (parser.len != 1) { send_ack(id, parser.seq, ACK_BAD_PARAM); return; }
      if (pl[0]) {
        estop_software = true;
        reset_required = true;
        motors_stop_all(true);
        pump_set(false);
        send_ack(id, parser.seq, ACK_OK);
      } else {
        // clearing software E-stop is only a *request*; MSG_CMD_RESET with
        // released physical E-stop is what actually clears the latch.
        send_ack(id, parser.seq, estop_software ? ACK_REJECTED : ACK_OK);
      }
      break;
    }
    case MSG_CMD_RESET: {
      if (estop_physical) { send_ack(id, parser.seq, ACK_REJECTED); return; }
      estop_software = false;
      watchdog_tripped = false;
      reset_required = false;
      fault_flags &= (uint8_t)~(FLT_STALL_FL | FLT_STALL_FR | FLT_STALL_RL |
                                FLT_STALL_RR | FLT_OVERCURR);
      for (uint8_t i = 0; i < 4; i++) { stall_since[i] = 0; pid[i].reset(); }
      last_cmd_ms = millis();
      send_ack(id, parser.seq, ACK_OK);
      break;
    }
    case MSG_CMD_CONFIG: {
      if (parser.len != 5) { send_ack(id, parser.seq, ACK_BAD_PARAM); return; }
      float v = rd_f32(pl + 1);
      uint8_t ok = ACK_OK;
      switch (pl[0]) {
        case CFG_KP: cfg_kp = v; break;
        case CFG_KI: cfg_ki = v; break;
        case CFG_KD: cfg_kd = v; break;
        case CFG_ACCEL_LIMIT: cfg_accel = max(v, 100.0f); break;
        case CFG_BATT_SCALE: cfg_batt_scale = v; break;
        case CFG_BATT_LOW_V: cfg_batt_low_v = v; break;
        case CFG_CURRENT_LIM_A: cfg_current_lim = v; break;
        default: ok = ACK_BAD_PARAM;
      }
      if (ok == ACK_OK && pl[0] <= CFG_KD)
        for (uint8_t i = 0; i < 4; i++)
          pid[i].init(cfg_kp, cfg_ki, cfg_kd, -255.0f, 255.0f);
      send_ack(id, parser.seq, ok);
      break;
    }
    default:
      send_ack(id, parser.seq, ACK_BAD_PARAM);
  }
}

// ------------------------------- Setup ---------------------------------
void setup() {
  Serial.begin(HOST_BAUD);
#if HOST_USE_SERIAL1
  HOST_SERIAL.begin(HOST_BAUD);
#endif
  proto_parser_init(&parser);

  for (uint8_t i = 0; i < 4; i++) {
    pinMode(ENC_A_PIN[i], INPUT_PULLUP);
    pinMode(ENC_B_PIN[i], INPUT_PULLUP);
    pinMode(MOTOR_PWM[i], OUTPUT);
    pinMode(MOTOR_DIR[i], OUTPUT);
    digitalWrite(MOTOR_DIR[i], HIGH);
    analogWrite(MOTOR_PWM[i], 0);
    pid[i].init(cfg_kp, cfg_ki, cfg_kd, -255.0f, 255.0f);
  }
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN[0]), isr_enc0, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN[1]), isr_enc1, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN[2]), isr_enc2, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN[3]), isr_enc3, RISING);

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(US_TRIG_PIN[i], OUTPUT);
    digitalWrite(US_TRIG_PIN[i], LOW);
    pinMode(US_ECHO_PIN[i], INPUT);
  }

  pinMode(PUMP_RELAY_PIN, OUTPUT);
  pump_set(false);
  pinMode(ESTOP_MONITOR_PIN, INPUT_PULLUP);
  pinMode(STATUS_LED_PIN, OUTPUT);
  pinMode(BATT_ADC_PIN, INPUT);

  // startup is a safe state: motors disabled until host commands arrive
  watchdog_tripped = true;
  last_cmd_ms = 0;

  uint8_t hello[2] = {PROTO_VERSION_MAJOR, PROTO_VERSION_MINOR};
  proto_send(HOST_SERIAL, MSG_HELLO, tx_seq++, hello, 2);
}

// -------------------------------- Loop ---------------------------------
void loop() {
  uint32_t now = millis();

  // 1) serial in
  while (HOST_SERIAL.available()) {
    if (proto_feed(&parser, (uint8_t)HOST_SERIAL.read())) handle_frame();
  }

  // 2) E-stop monitor (hardware chain cuts power independently)
  bool es = digitalRead(ESTOP_MONITOR_PIN);
  estop_physical = ESTOP_ACTIVE_LOW ? (es == LOW) : (es == HIGH);
  if (estop_physical) {
    reset_required = true;
    motors_stop_all(true);
    pump_set(false);
  }

  // 3) watchdog: host silent -> stop
  if (!watchdog_tripped && (now - last_cmd_ms > COMMAND_TIMEOUT_MS)) {
    watchdog_tripped = true;
    motors_stop_all(true);
    pump_set(false);
  }

  // 4) control loop
  if (now - last_control_ms >= (1000 / CONTROL_HZ)) {
    float dt = (now - last_control_ms) / 1000.0f;
    last_control_ms = now;
    control_tick(dt);
  }

  // 5) ultrasonics
  ultrasonic_update();

  // 6) battery (5 Hz, averaged)
  if (now - last_batt_ms >= 200) {
    last_batt_ms = now;
    uint32_t acc = 0;
    for (uint8_t i = 0; i < 8; i++) acc += analogRead(BATT_ADC_PIN);
    battery_v = (acc / 8.0f) * cfg_batt_scale;
    if (battery_v < cfg_batt_low_v) {
      if (low_batt_since == 0) low_batt_since = now;
      else if (now - low_batt_since > 3000) fault_flags |= FLT_LOW_BATT;
    } else {
      low_batt_since = 0;
      fault_flags &= ~FLT_LOW_BATT;
    }
  }

  // 7) pump hard timeout + interlock re-check
  if (pump_on) {
    if (now - pump_on_since > pump_max_ms || !pump_allowed()) pump_set(false);
  }

  // 8) telemetry
  if (now - last_telem_ms >= (1000 / TELEMETRY_HZ)) {
    last_telem_ms = now;
    send_telemetry();
  }

  // 9) status LED: solid = OK, fast blink = fault/estop, slow = watchdog
  uint32_t blink = reset_required ? 100 : (watchdog_tripped ? 500 : 0);
  digitalWrite(STATUS_LED_PIN, blink ? ((now / blink) & 1) : HIGH);
}
