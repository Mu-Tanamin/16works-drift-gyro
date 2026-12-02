#pragma once

#include <Arduino.h>
#include <math.h>
#include "config.h"

// ============================================================================
// DUAL-MODE DRIFT CONTROL ENGINE (Normal Rate P+D + Drift-Tuned AVCS)
// - CH3 Negative (<1490 µs): Pure Normal Rate Mode (P + D, heading_deg = 0)
// - CH3 Positive (>1510 µs): Drift-Tuned AVCS (P + Leaky-I + D) with
//   anti-creep deadband, anti-windup clamp, and driver steering washout.
// - Separated P-Path (intuitive Damping LPF) and D-Path (band-limited lead)
//   so Damping NEVER induces phase lag into Predictive D.
// - Asymmetric Slew Rate applies ONLY to gyro correction (zero driver lag).
// ============================================================================
namespace DriftControl {

constexpr float GYRO_DEADBAND_DPS = 0.40f;
constexpr float AVCS_DEADBAND_DPS = 0.75f;  // Anti-creep deadband for heading integrator
constexpr float AVCS_BASE_LEAK_S  = 0.70f;  // Gentle natural decay (1/s -> tau ~1.43s)
constexpr float TWO_PI_F          = 6.2831853f;
constexpr float CURVE_REF_DPS     = 220.0f;

struct State {
  float filtered_p   = 0.0f;  // P-path filtered yaw rate (deg/s)
  float prev_rate_d  = 0.0f;  // Previous clean rate for D-path (deg/s)
  float filtered_d   = 0.0f;  // Band-limited angular acceleration (deg/s^2)
  float heading_deg  = 0.0f;  // Leaky AVCS integrated heading angle (deg, 0 in Normal)
  float current_corr = 0.0f;  // Asymmetric slew-limited gyro correction (µs)
  float servo_cmd_us = (float)SERVO_NATIVE_CENTER;
};

struct Input {
  float   raw_gyro_dps = 0.0f;  // (raw_z - offset) / 65.6f
  int16_t ch1_pwm      = 1500;  // Filtered CH1 steering pulse (1000..2000 µs)
  float   ch3_gain     = 0.0f;  // Symmetric CH3 gain (0.0..1.0, locked 1500 µs center)
  bool    avcs_mode    = false; // false = Normal Rate (CH3-), true = Drift AVCS (CH3+)
};

static inline float clampf(float v, float lo, float hi) {
  if (!isfinite(v)) return 0.0f;
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline void reset(State& st, int16_t servo_center_us) {
  st.filtered_p   = 0.0f;
  st.prev_rate_d  = 0.0f;
  st.filtered_d   = 0.0f;
  st.heading_deg  = 0.0f;
  st.current_corr = 0.0f;
  st.servo_cmd_us = (float)servo_center_us;
}

// Compute one deterministic control step and return servo target in µs
inline int16_t step(State& st, const GyroConfig& cfg, const Input& in, float dt) {
  if (!isfinite(dt) || dt < 0.0005f) dt = 0.0025f;
  if (dt > 0.05f) dt = 0.05f;

  const ProfileSpec& prof = getProfileSpec(cfg.profile);
  const int16_t servo_center = SERVO_NATIVE_CENTER + cfg.servo_trim;
  const int16_t min_lim = (cfg.limit_left < cfg.limit_right) ? cfg.limit_left : cfg.limit_right;
  const int16_t max_lim = (cfg.limit_left > cfg.limit_right) ? cfg.limit_left : cfg.limit_right;

  // 1. Driver Steering Input referenced strictly to TX 1500 µs center
  int16_t raw_st = constrain(in.ch1_pwm, (int16_t)1000, (int16_t)2000) - 1500;
  if (abs(raw_st) <= 3) raw_st = 0;

  // 2. Smooth Continuous Gyro Deadband (eliminates static sensor floor noise)
  float rate = isfinite(in.raw_gyro_dps) ? in.raw_gyro_dps : 0.0f;
  float rate_clean = 0.0f;
  if (fabsf(rate) > GYRO_DEADBAND_DPS) {
    rate_clean = (rate > 0.0f) ? (rate - GYRO_DEADBAND_DPS) : (rate + GYRO_DEADBAND_DPS);
  }

  const float damp_norm = clampf((float)cfg.damping / 100.0f, 0.0f, 1.0f);

  // 3. Separated D-Path: Band-Limited Predictive Derivative (BEFORE P-Damper!)
  //    Damping lowers D cutoff (22Hz -> 7Hz) & attenuates high-gain D-chatter
  //    independently of P-LPF so there is zero stacked-LPF phase lag.
  const float raw_deriv = (rate_clean - st.prev_rate_d) / dt;
  st.prev_rate_d = rate_clean;
  const float fc_d    = 22.0f - (15.0f * damp_norm);
  const float tau_d   = 1.0f / (TWO_PI_F * fc_d);
  const float alpha_d = dt / (tau_d + dt);
  st.filtered_d += alpha_d * (raw_deriv - st.filtered_d);
  if (rate_clean == 0.0f && fabsf(st.filtered_d) < 2.0f) {
    st.filtered_d = 0.0f;
  }

  // 4. Separated P-Path: Intuitive Anti-Wobble Damping LPF
  //    0% Damping -> 55 Hz (crisp/raw), 100% Damping -> 12 Hz (strong anti-wobble)
  const float fc_p      = 55.0f - (43.0f * damp_norm);
  const float tau_p     = 1.0f / (TWO_PI_F * fc_p);
  const float alpha_p   = dt / (tau_p + dt);
  st.filtered_p += alpha_p * (rate_clean - st.filtered_p);
  if (rate_clean == 0.0f && fabsf(st.filtered_p) < 0.08f) {
    st.filtered_p = 0.0f;
  }

  // 5. Monotonic Center-Softening Curve (preserves full mid-range holding power)
  //    f(u) = u^2 / (0.35 + 0.65*u): f(0)=0, f'(0)=0, f(1)=1, bounded slope at high yaw
  const float sign_p   = (st.filtered_p >= 0.0f) ? 1.0f : -1.0f;
  const float abs_p    = fabsf(st.filtered_p);
  float u              = abs_p / CURVE_REF_DPS;
  if (u > 2.5f) u = 2.5f;
  const float smooth_u = (u * u) / (0.35f + 0.65f * u);
  const float shaped_u = (1.0f - prof.expo) * u + prof.expo * smooth_u;
  const float shaped_rate = sign_p * (shaped_u * CURVE_REF_DPS);

  // 6. Pure Normal Rate P + Soft-Clamped Predictive D + Optional Drift-Tuned AVCS (Leaky-I)
  const float p_term   = shaped_rate * prof.base_p;
  const float d_scale  = prof.base_d * (1.0f - 0.80f * damp_norm);
  const float d_raw_us = st.filtered_d * d_scale;
  const float d_term   = (prof.d_max_us * d_raw_us) / (prof.d_max_us + fabsf(d_raw_us));

  // 7. CH3 Remote Gain, App Sensitivity Scale (50.0 = 1.00x) & Steering Ratio
  const float ch3_gain     = clampf(in.ch3_gain, 0.0f, 1.0f);
  const float sens_scale   = clampf((float)cfg.sensitivity_x10 / 500.0f, 0.0f, 2.0f);
  const float driver_ratio = (float)abs(raw_st) / 500.0f;
  const float prio_norm    = clampf((float)cfg.st_priority / 100.0f, 0.0f, 1.0f);
  float active_gain        = ch3_gain * sens_scale * (1.0f - (driver_ratio * prio_norm));
  if (active_gain < 0.0f) active_gain = 0.0f;

  // Drift-Tuned AVCS (CH3 Positive Only): Leaky Heading Hold with Steering Washout
  float i_term = 0.0f;
  if (in.avcs_mode && ch3_gain > 0.0f) {
    // Integrate only above anti-creep deadband so wheels never creep at standstill
    if (fabsf(rate) > AVCS_DEADBAND_DPS) {
      float rate_i = (rate > 0.0f) ? (rate - AVCS_DEADBAND_DPS) : (rate + AVCS_DEADBAND_DPS);
      st.heading_deg += rate_i * dt;
    }

    // Leaky decay: gentle hold straight/mid-drift, rapid washout when driver steers!
    const float steer_wash = driver_ratio * prof.avcs_washout * (0.5f + prio_norm);
    const float leak_rate  = AVCS_BASE_LEAK_S + steer_wash;
    float decay_factor     = 1.0f - (leak_rate * dt);
    if (decay_factor < 0.0f) decay_factor = 0.0f;
    st.heading_deg *= decay_factor;

    // Anti-windup clamp & clean zero snap
    st.heading_deg = clampf(st.heading_deg, -prof.avcs_max_deg, prof.avcs_max_deg);
    if (fabsf(st.heading_deg) < 0.05f && fabsf(rate) <= AVCS_DEADBAND_DPS) {
      st.heading_deg = 0.0f;
    }
    i_term = st.heading_deg * prof.base_i;
  } else {
    st.heading_deg = 0.0f; // Pure Normal Rate Mode -> zero integral carry-over
  }

  float target_corr = (p_term + i_term + d_term) * active_gain;
  if (cfg.is_reversed) {
    target_corr = -target_corr;
  }

  // Clamp correction within available EPA travel (anti-windup)
  const int16_t travel_r = abs(max_lim - servo_center);
  const int16_t travel_l = abs(servo_center - min_lim);
  float max_travel = (float)((travel_r > travel_l) ? travel_r : travel_l);
  if (max_travel < 50.0f) max_travel = 50.0f;
  target_corr = clampf(target_corr, -max_travel, max_travel);

  // 8. Asymmetric Slew Rate Limiter (Gyro Correction ONLY — Zero Driver Hand Lag)
  const float micro_db  = 0.4f + (1.6f * damp_norm); // 0.4..2.0 µs anti-chatter hysteresis
  const float diff_corr = target_corr - st.current_corr;
  const bool returning_to_zero = (fabsf(target_corr) < 0.25f);

  if (returning_to_zero && fabsf(st.current_corr) <= micro_db) {
    st.current_corr = 0.0f; // Always return cleanly to exact 0.0 straight-ahead
  } else if (returning_to_zero || fabsf(diff_corr) > micro_db) {
    const bool is_snapping = (target_corr * st.current_corr < 0.0f) ||
                             (fabsf(target_corr) > fabsf(st.current_corr));
    float return_spd = prof.return_us_s * (1.0f - 0.22f * damp_norm);
    const float safe_min_return = prof.snap_us_s * 0.45f;
    if (return_spd < safe_min_return) return_spd = safe_min_return;

    const float speed_limit = is_snapping ? prof.snap_us_s : return_spd;
    const float max_step    = speed_limit * dt;
    st.current_corr += clampf(diff_corr, -max_step, max_step);
  }

  // 9. Combine Direct Steering + Native Center (1520 + Sub-Trim) - Gyro Correction
  float final_us = (float)servo_center + (float)raw_st - st.current_corr;
  final_us = clampf(final_us, (float)min_lim, (float)max_lim);
  st.servo_cmd_us = final_us;

  return (int16_t)(final_us + 0.5f);
}

// Clean pass-through helper for I2C sensor fault (never stalls driver steering!)
inline int16_t stepPassThrough(State& st, const GyroConfig& cfg, int16_t ch1_pwm) {
  const int16_t servo_center = SERVO_NATIVE_CENTER + cfg.servo_trim;
  const int16_t min_lim = (cfg.limit_left < cfg.limit_right) ? cfg.limit_left : cfg.limit_right;
  const int16_t max_lim = (cfg.limit_left > cfg.limit_right) ? cfg.limit_left : cfg.limit_right;

  int16_t raw_st = constrain(ch1_pwm, (int16_t)1000, (int16_t)2000) - 1500;
  if (abs(raw_st) <= 3) raw_st = 0;

  reset(st, servo_center);
  int16_t target = constrain((int16_t)(servo_center + raw_st), min_lim, max_lim);
  st.servo_cmd_us = (float)target;
  return target;
}

} // namespace DriftControl
