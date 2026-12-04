#pragma once

#include <Arduino.h>
#include "config.h"

// ============================================================================
// SERVO PWM OUTPUT (ESP32 Arduino Core 3.x LEDC, 333 Hz AFRC D2114TG-S / 50 Hz)
// Accepts floating-point µs to preserve full 14-bit sub-microsecond (0.183 µs)
// PWM resolution — eliminates integer 1 µs quantization steps during return!
// ============================================================================
class ServoOutput {
public:
  void begin(uint16_t freq_hz) {
    freq_hz_ = (freq_hz == 50) ? 50 : 333;
    if (attached_) {
      ledcDetach(PIN_SERVO_OUT);
    }
    attached_ = ledcAttach(PIN_SERVO_OUT, freq_hz_, SERVO_TIMER_RES_BITS);
  }

  void writeUs(float pwm_us) {
    if (!attached_) return;
    if (!isfinite(pwm_us)) pwm_us = (float)SERVO_NATIVE_CENTER;
    if (pwm_us < 800.0f)  pwm_us = 800.0f;
    if (pwm_us > 2200.0f) pwm_us = 2200.0f;

    // 14-bit duty @ 333Hz -> ~5.46 counts per µs (0.183 µs fine resolution)
    float duty_f = (pwm_us * (float)freq_hz_ * (float)SERVO_MAX_DUTY) / 1000000.0f;
    uint32_t duty = (uint32_t)(duty_f + 0.5f);
    if (duty > SERVO_MAX_DUTY) duty = SERVO_MAX_DUTY;
    ledcWrite(PIN_SERVO_OUT, duty);
    last_us_f_ = pwm_us;
  }

  uint16_t frequency() const { return freq_hz_; }
  int16_t lastUs() const { return (int16_t)(last_us_f_ + 0.5f); }
  float lastUsFloat() const { return last_us_f_; }

private:
  uint16_t freq_hz_   = 333;
  float    last_us_f_ = (float)SERVO_NATIVE_CENTER;
  bool     attached_  = false;
};
