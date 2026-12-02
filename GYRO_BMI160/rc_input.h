#pragma once

#include <Arduino.h>
#include "config.h"

// ============================================================================
// LOW-LATENCY RC RECEIVER INPUT (Integer-Only ISRs + Deterministic Filtering)
// Zero float math in ISR -> safe & ultra-fast on ESP32-C3 single-core RISC-V!
// ============================================================================
namespace RCInput {

static portMUX_TYPE s_rc_mux = portMUX_INITIALIZER_UNLOCKED;

// Raw ISR-owned state (only accessed via s_rc_mux)
static volatile uint32_t s_ch1_rise_us  = 0;
static volatile uint32_t s_ch3_rise_us  = 0;
static volatile uint16_t s_ch1_raw_us   = 1500;
static volatile uint16_t s_ch3_raw_us   = 1500;
static volatile uint32_t s_ch1_last_us  = 0;
static volatile uint32_t s_ch3_last_us  = 0;
static volatile bool     s_ch1_has_rx   = false;
static volatile bool     s_ch3_has_rx   = false;
static volatile bool     s_ch1_dirty    = false;
static volatile bool     s_ch3_dirty    = false;

// Main-loop-owned filter state (never touched by ISR)
static int16_t s_ch3_med_buf[3] = {1500, 1500, 1500};
static uint8_t s_ch3_med_idx    = 0;
static float   s_ch1_ema        = 1500.0f;
static float   s_ch3_ema        = 1500.0f;
static int16_t s_ch1_pwm        = 1500;
static int16_t s_ch3_pwm        = 1500;
static bool    s_signal_lost    = true;

static inline int16_t median3(const int16_t buf[3]) {
  int16_t a = buf[0], b = buf[1], c = buf[2];
  if (a > b) { int16_t t = a; a = b; b = t; }
  if (b > c) { int16_t t = b; b = c; c = t; }
  if (a > b) { int16_t t = a; a = b; b = t; }
  return b;
}

// Integer-only ISR (< 2 µs)
void IRAM_ATTR isrCH1() {
  uint32_t now = micros();
  if (digitalRead(PIN_CH1_IN) == HIGH) {
    s_ch1_rise_us = now;
  } else {
    uint32_t pulse = now - s_ch1_rise_us;
    if (pulse >= 850UL && pulse <= 2150UL) {
      portENTER_CRITICAL_ISR(&s_rc_mux);
      s_ch1_raw_us  = (uint16_t)pulse;
      s_ch1_last_us = now;
      s_ch1_has_rx  = true;
      s_ch1_dirty   = true;
      portEXIT_CRITICAL_ISR(&s_rc_mux);
    }
  }
}

void IRAM_ATTR isrCH3() {
  uint32_t now = micros();
  if (digitalRead(PIN_CH3_IN) == HIGH) {
    s_ch3_rise_us = now;
  } else {
    uint32_t pulse = now - s_ch3_rise_us;
    if (pulse >= 850UL && pulse <= 2150UL) {
      portENTER_CRITICAL_ISR(&s_rc_mux);
      s_ch3_raw_us  = (uint16_t)pulse;
      s_ch3_last_us = now;
      s_ch3_has_rx  = true;
      s_ch3_dirty   = true;
      portEXIT_CRITICAL_ISR(&s_rc_mux);
    }
  }
}

inline void begin() {
  pinMode(PIN_CH1_IN, INPUT_PULLUP);
  pinMode(PIN_CH3_IN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_CH1_IN), isrCH1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_CH3_IN), isrCH3, CHANGE);
}

// Call once at the start of every 400 Hz control loop iteration
inline void update(uint32_t now_us) {
  uint16_t raw_ch1 = 1500, raw_ch3 = 1500;
  uint32_t last_ch1_us = 0;
  bool ch1_new = false, ch3_new = false, ch1_rx = false;

  portENTER_CRITICAL(&s_rc_mux);
  ch1_new     = s_ch1_dirty;
  ch3_new     = s_ch3_dirty;
  raw_ch1     = s_ch1_raw_us;
  raw_ch3     = s_ch3_raw_us;
  last_ch1_us = s_ch1_last_us;
  ch1_rx      = s_ch1_has_rx;
  s_ch1_dirty = false;
  s_ch3_dirty = false;
  portEXIT_CRITICAL(&s_rc_mux);

  s_signal_lost = (!ch1_rx) || ((uint32_t)(now_us - last_ch1_us) > 200000UL);

  if (ch1_new) {
    // Adaptive Anti-Jitter EMA (Zero dead-frame delay on 50 Hz receivers!):
    // - Fast driver flick (>15 µs delta): α = 0.85 -> immediate response on frame 1
    // - Holding steady / parked (<=15 µs): α = 0.45 -> kills receiver jitter cleanly
    float delta = fabsf((float)raw_ch1 - s_ch1_ema);
    float alpha = (delta > 15.0f) ? 0.85f : 0.45f;
    s_ch1_ema += alpha * ((float)raw_ch1 - s_ch1_ema);
    int16_t target = (int16_t)(s_ch1_ema + 0.5f);

    // Center Snap ±3 µs -> locked 1500 µs (Anti-Jitter)
    if (abs(target - 1500) <= 3) {
      target = 1500;
      s_ch1_ema = 1500.0f;
    }

    // 2 µs Hysteresis Deadband
    if (abs(target - s_ch1_pwm) >= 2 || target == 1500) {
      s_ch1_pwm = target;
    }
  }

  if (ch3_new) {
    s_ch3_med_buf[s_ch3_med_idx] = (int16_t)raw_ch3;
    s_ch3_med_idx = (uint8_t)((s_ch3_med_idx + 1) % 3);
    int16_t med = median3(s_ch3_med_buf);

    // Heavy EMA on CH3 Gain Knob (α = 0.25)
    s_ch3_ema = (s_ch3_ema * 0.75f) + ((float)med * 0.25f);
    int16_t target = (int16_t)(s_ch3_ema + 0.5f);

    // Center Snap ±5 µs -> locked 1500 µs
    if (abs(target - 1500) <= 5) {
      target = 1500;
      s_ch3_ema = 1500.0f;
    }

    // 4 µs Hysteresis Deadband
    if (abs(target - s_ch3_pwm) >= 4 || target == 1500) {
      s_ch3_pwm = target;
    }
  }
}

inline int16_t getCH1() { return s_ch1_pwm; }
inline int16_t getCH3() { return s_ch3_pwm; }
inline bool isSignalLost() { return s_signal_lost; }

// CH3 Invariant: Locked center 1500 µs ±10 µs = 0%, symmetric 0..100% both sides
// Dual-Mode Selection (DasMikro style):
//   CH3 < 1490 µs (Negative) -> Normal Rate Mode (P + D)
//   CH3 > 1510 µs (Positive) -> Drift-Tuned AVCS Mode (P + Leaky-I + D)
inline float getCH3Gain() {
  int16_t ch3 = constrain(s_ch3_pwm, (int16_t)1000, (int16_t)2000);
  int16_t offset = abs(ch3 - 1500);
  if (offset <= 10) return 0.0f;
  float gain = (float)offset / 490.0f;
  return (gain > 1.0f) ? 1.0f : gain;
}

inline bool isCH3AvcsMode() {
  int16_t ch3 = constrain(s_ch3_pwm, (int16_t)1000, (int16_t)2000);
  return (ch3 > 1510);
}

} // namespace RCInput
