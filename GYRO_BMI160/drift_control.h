#pragma once

#include <Arduino.h>
#include <math.h>
#include "config.h"

// ============================================================================
// DUAL-MODE DRIFT CONTROL ENGINE (V4.3 — Hydraulic Smooth Return Edition)
// - CH3 Negative (<1490 µs): Pure Normal Rate Mode (P + D, heading_deg = 0)
// - CH3 Positive (>1510 µs): Drift-Tuned AVCS (P + Smooth Leaky-I + D)
//   * Uses filtered_p into heading integrator (zero raw-noise stepping)
//   * Adaptive straight-line unwind (planted mid-drift, smooth glide straight)
//   * Progressive quadratic steering washout (rock-solid on tiny hand trims,
//     fast release on real transition flicks)
// - Hydraulic Soft-Landing Return: full snap speed into slides, velocity-capped
//   exponential feathering on return (zero micro_db stair-stepping, full 14-bit
//   sub-microsecond servo glide).
// ============================================================================
namespace DriftControl {

constexpr float GYRO_DEADBAND_DPS   = 0.40f;
constexpr float AVCS_DEADBAND_DPS   = 0.65f;  // Smooth anti-creep deadband on filtered_p
constexpr float AVCS_DRIFT_LEAK_S   = 0.55f;  // Strong hold while actively drifting (tau ~1.8s)
constexpr float AVCS_STRAIGHT_LEAK_S= 1.45f;  // Smooth unwind when car settles straight (tau ~0.69s)
constexpr float TWO_PI_F            = 6.2831853f;
constexpr float CURVE_REF_DPS       = 220.0f;

struct State {
  float filtered_p   = 0.0f;  // P-path filtered yaw rate (deg/s)
  float prev_rate_d  = 0.0f;  // Previous clean rate for D-path (deg/s)
  float filtered_d   = 0.0f;  // Band-limited angular acceleration (deg/s^2)
  float heading_deg  = 0.0f;  // Leaky AVCS integrated heading angle (deg, 0 in Normal)
  float current_corr = 0.0f;  // Smooth gyro correction (µs)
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

// Compute one deterministic 400 Hz control step and return float servo target (µs)
inline float step(State& st, const GyroConfig& cfg, const Input& in, float dt) {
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
  const float raw_deriv = (rate_clean - st.prev_rate_d) / dt;
  st.prev_rate_d = rate_clean;
  const float fc_d    = 22.0f - (15.0f * damp_norm);
  const float tau_d   = 1.0f / (TWO_PI_F * fc_d);
  const float alpha_d = dt / (tau_d + dt);
  st.filtered_d += alpha_d * (raw_deriv - st.filtered_d);
  if (rate_clean == 0.0f && fabsf(st.filtered_d) < 2.0f) {
    st.filtered_d = 0.0f;
  }

  // 4. Separated P-Path: Intuitive Anti-Wobble Damping LPF (55 Hz -> 12 Hz)
  const float fc_p    = 55.0f - (43.0f * damp_norm);
  const float tau_p   = 1.0f / (TWO_PI_F * fc_p);
  const float alpha_p = dt / (tau_p + dt);
  st.filtered_p += alpha_p * (rate_clean - st.filtered_p);
  if (rate_clean == 0.0f && fabsf(st.filtered_p) < 0.05f) {
    st.filtered_p = 0.0f;
  }

  // 5. Monotonic Center-Softening Curve (preserves full mid-range holding power)
  const float sign_p   = (st.filtered_p >= 0.0f) ? 1.0f : -1.0f;
  const float abs_p    = fabsf(st.filtered_p);
  float u              = abs_p / CURVE_REF_DPS;
  if (u > 2.5f) u = 2.5f;
  const float smooth_u    = (u * u) / (0.35f + 0.65f * u);
  const float shaped_u    = (1.0f - prof.expo) * u + prof.expo * smooth_u;
  const float shaped_rate = sign_p * (shaped_u * CURVE_REF_DPS);

  // 6. Rate P + Soft-Clamped Predictive D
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

  // 8. Drift-Tuned Smooth AVCS (CH3 Positive Only)
  float i_term = 0.0f;
  if (in.avcs_mode && ch3_gain > 0.0f) {
    // Feed filtered_p (already low-pass smoothed!) through continuous deadband
    if (abs_p > AVCS_DEADBAND_DPS) {
      float rate_i = (st.filtered_p > 0.0f)
                   ? (st.filtered_p - AVCS_DEADBAND_DPS)
                   : (st.filtered_p + AVCS_DEADBAND_DPS);
      st.heading_deg += rate_i * dt;
    }

    // Smooth blend between strong mid-drift hold (0.55/s) & gentle straight unwind (1.45/s)
    float active_rot_blend = clampf(abs_p / 18.0f, 0.0f, 1.0f);
    float base_leak = AVCS_STRAIGHT_LEAK_S
                    + active_rot_blend * (AVCS_DRIFT_LEAK_S - AVCS_STRAIGHT_LEAK_S);

    // Progressive quadratic steering washout:
    // Tiny steering adjustments (<15%) keep AVCS smooth & steady;
    // Large transition steering (>35%) washes out heading rapidly & cleanly!
    const float wash_curve = driver_ratio * (0.25f + 0.75f * driver_ratio);
    const float steer_wash = wash_curve * prof.avcs_washout * (0.5f + prio_norm);
    const float leak_rate  = base_leak + steer_wash;

    // Exact exponential decay factor: 1 / (1 + leak * dt) (unconditionally stable)
    st.heading_deg /= (1.0f + leak_rate * dt);

    st.heading_deg = clampf(st.heading_deg, -prof.avcs_max_deg, prof.avcs_max_deg);
    if (fabsf(st.heading_deg) < 0.01f && abs_p <= AVCS_DEADBAND_DPS) {
      st.heading_deg = 0.0f;
    }
    i_term = st.heading_deg * prof.base_i;
  } else {
    st.heading_deg = 0.0f;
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

  // 9. Asymmetric Snap + Hydraulic Soft-Landing Return (Gyro Correction ONLY)
  const float diff_corr   = target_corr - st.current_corr;
  const bool  is_snapping = (target_corr * st.current_corr < 0.0f) ||
                            (fabsf(target_corr) > fabsf(st.current_corr));

  if (is_snapping) {
    // Small anti-buzz gate (0.25..0.55 µs) ONLY when increasing angle to silence idle noise
    const float snap_gate = 0.25f + (0.30f * damp_norm);
    if (fabsf(diff_corr) > snap_gate) {
      const float max_snap_step = prof.snap_us_s * dt;
      st.current_corr += clampf(diff_corr, -max_snap_step, max_snap_step);
    }
  } else {
    // Hydraulic Smooth Return: ZERO deadzone (no stair-stepping!)
    // Velocity-capped at return_spd, then exponentially feathers into center!
    float return_spd = prof.return_us_s * (1.0f - 0.22f * damp_norm);
    const float safe_min_return = prof.snap_us_s * 0.45f;
    if (return_spd < safe_min_return) return_spd = safe_min_return;

    const float return_bw_hz = prof.return_smooth_hz * (1.0f - 0.28f * damp_norm);
    const float tau_ret      = 1.0f / (TWO_PI_F * return_bw_hz);
    const float alpha_ret    = dt / (tau_ret + dt);

    const float exp_step     = diff_corr * alpha_ret;
    const float max_ret_step = return_spd * dt;
    st.current_corr += clampf(exp_step, -max_ret_step, max_ret_step);

    if (fabsf(target_corr) < 0.02f && fabsf(st.current_corr) < 0.02f) {
      st.current_corr = 0.0f;
    }
  }

  // 10. Combine Direct Steering + Native Center (1520 + Sub-Trim) - Smooth Gyro Correction
  float final_us = (float)servo_center + (float)raw_st - st.current_corr;
  final_us = clampf(final_us, (float)min_lim, (float)max_lim);
  st.servo_cmd_us = final_us;

  return final_us;
}

// Clean pass-through helper for I2C sensor fault (never stalls driver steering!)
inline float stepPassThrough(State& st, const GyroConfig& cfg, int16_t ch1_pwm) {
  const int16_t servo_center = SERVO_NATIVE_CENTER + cfg.servo_trim;
  const int16_t min_lim = (cfg.limit_left < cfg.limit_right) ? cfg.limit_left : cfg.limit_right;
  const int16_t max_lim = (cfg.limit_left > cfg.limit_right) ? cfg.limit_left : cfg.limit_right;

  int16_t raw_st = constrain(ch1_pwm, (int16_t)1000, (int16_t)2000) - 1500;
  if (abs(raw_st) <= 3) raw_st = 0;

  reset(st, servo_center);
  int16_t target = constrain((int16_t)(servo_center + raw_st), min_lim, max_lim);
  st.servo_cmd_us = (float)target;
  return (float)target;
}

} // namespace DriftControl
