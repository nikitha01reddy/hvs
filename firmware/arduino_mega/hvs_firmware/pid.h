#ifndef HVS_PID_H
#define HVS_PID_H

// Velocity PID with anti-windup (clamped integrator) and derivative on
// measurement. Units: error in ticks/s, output in PWM counts (-255..255).
struct Pid {
  float kp, ki, kd;
  float integ;
  float prev_meas;
  float out_min, out_max;

  void init(float p, float i, float d, float omin, float omax) {
    kp = p; ki = i; kd = d; out_min = omin; out_max = omax;
    reset();
  }
  void reset() { integ = 0.0f; prev_meas = 0.0f; }

  float update(float setpoint, float meas, float dt) {
    float err = setpoint - meas;
    float p = kp * err;
    integ += ki * err * dt;
    // clamp integrator to output range (anti-windup)
    if (integ > out_max) integ = out_max;
    if (integ < out_min) integ = out_min;
    float d = (dt > 0.0f) ? -kd * (meas - prev_meas) / dt : 0.0f;
    prev_meas = meas;
    float out = p + integ + d;
    if (out > out_max) out = out_max;
    if (out < out_min) out = out_min;
    return out;
  }
};

#endif // HVS_PID_H
