#pragma once

#include <Arduino.h>
#include "config.h"

// ============================================================================
// SERVO PWM OUTPUT (ESP32 Arduino Core 3.x LEDC, 333 Hz AFRC D2114TG-S / 50 Hz)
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

  void writeUs(int16_t pwm_us) {
    if (!attached_) return;
    pwm_us = constrain(pwm_us, (int16_t)800, (int16_t)2200);
    // duty = (pwm_us / (1e6 / freq)) * MAX_DUTY
    float duty_f = ((float)pwm_us * (float)freq_hz_ * (float)SERVO_MAX_DUTY) / 1000000.0f;
    uint32_t duty = (uint32_t)(duty_f + 0.5f);
    if (duty > SERVO_MAX_DUTY) duty = SERVO_MAX_DUTY;
    ledcWrite(PIN_SERVO_OUT, duty);
    last_us_ = pwm_us;
  }

  uint16_t frequency() const { return freq_hz_; }
  int16_t lastUs() const { return last_us_; }

private:
  uint16_t freq_hz_  = 333;
  int16_t  last_us_  = SERVO_NATIVE_CENTER;
  bool     attached_ = false;
};
