/*
 * =====================================================================================
 *  16WORKs DRIFT GYRO — BMI160 EDITION (V4.0 - PURE NORMAL RATE MODE)
 *  Target Board : ESP32-C3 Super Mini (ESP32 Arduino Core 3.x, CPU 80 MHz)
 *  Sensor       : Bosch BMI160 via I2C (SDA=GPIO6, SCL=GPIO7, 400 kHz, 800 Hz OSR4)
 *  Servo        : AFRC D2114TG-S (GPIO4, 333 Hz PWM, 14-bit, Native Center 1520 µs)
 *  RC Inputs    : CH1 Steering = GPIO2, CH3 Gain = GPIO3 (1500 µs locked = 0%)
 *  Onboard UI   : WS2812 RGB LED = GPIO8 (ESP32-C3 Plus), BOOT Button = GPIO9
 * =====================================================================================
 *  Architecture Highlights (4-Layer Anti-Conflict Design):
 *   1. Modular Tabs : config.h / bmi160_i2c.h / rc_input.h / drift_control.h /
 *                     servo_out.h / ble_tuner.h (One-way data flow in loop())
 *   2. Simplified   : 5 Co-Tuned Profiles (Safe/Smooth/Standard/Track/Expert) +
 *                     Intuitive Damping (0-100%) + Steering Priority (0-100%) + CH3 Gain
 *                     (Switching Profile preserves user's Damping & Priority values)
 *   3. Real-Time    : Integer-only RC ISRs (<2 µs), Deterministic 400 Hz loop (2500 µs),
 *                     Double-Buffered BLE Config Mailbox, Idle-Only NVS Save
 *   4. Isolated     : NVS "gyro_bmi", BLE "16WORKs-BMI-XXXX", UUID "16b00001-..."
 *                     (Zero interference with legacy MPU6050 V3.4 firmware/UI)
 * =====================================================================================
 */

#include "config.h"
#include "bmi160_i2c.h"
#include "rc_input.h"
#include "servo_out.h"
#include "drift_control.h"
#include "ble_tuner.h"

// Uncomment to run built-in control math & BLE parser self-test over Serial at boot
// #define SELFTEST

// ============================================================================
// FORWARD DECLARATIONS (Required for ESP32 Arduino Core 3.x)
// ============================================================================
void setStatusRGB(uint8_t r, uint8_t g, uint8_t b);
void showProfileRGB(uint8_t profile);
void blinkLEDWarning(int count, int on_ms, uint8_t r = 36, uint8_t g = 0, uint8_t b = 0);
void calibrateGyroOffset(bool from_boot);
void runControlTick(float dt);
void runSetupMode();
void handleButton();
void blinkSetupLED();
#ifdef SELFTEST
void runSelfTest();
#endif

// ============================================================================
// MAIN ORCHESTRATOR STATE (Single Owner: Main Loop)
// ============================================================================
enum SystemState : uint8_t {
  STATE_CALIBRATING = 0,
  STATE_NORMAL,
  STATE_SET_LEFT_LIMIT,
  STATE_SET_RIGHT_LIMIT,
  STATE_SET_REVERSE
};

ConfigStore         configStore;
BMI160Driver        bmi;
ServoOutput         servo;
DriftControl::State ctrlState;

GyroConfig   active_cfg{};
char         active_pin[9]        = "1616";
float        gyro_z_offset        = 0.0f;
int16_t      last_valid_raw_z     = 0;

SystemState  currentState         = STATE_CALIBRATING;
bool         pending_save         = false;
bool         pending_calibrate    = false;
bool         pending_pwm_reinit   = false;

uint32_t     last_control_us      = 0;
uint32_t     last_ble_notify_ms   = 0;
uint32_t     last_nvs_save_ms     = 0;

// Hardware BOOT button state
bool         is_btn_pressed       = false;
uint32_t     btn_press_ms         = 0;
bool         temp_reverse         = false;

// ============================================================================
// ONBOARD WS2812 RGB LED (GPIO 8 — ESP32-C3 SuperMini Plus, Core 3.x Built-In)
// Cached writes: only transmits RMT pulse when color changes -> 0 loop jitter!
// ============================================================================
static uint8_t s_last_r = 255, s_last_g = 255, s_last_b = 255;

void setStatusRGB(uint8_t r, uint8_t g, uint8_t b) {
  if (r == s_last_r && g == s_last_g && b == s_last_b) return;
  s_last_r = r;
  s_last_g = g;
  s_last_b = b;
  rgbLedWrite(PIN_LED, r, g, b);
}

void showProfileRGB(uint8_t profile) {
  // Dim, low-heat Mode colors matching index.html mode dot
  switch (profile) {
    case 1:  setStatusRGB(0,  12, 28); break; // Mode 1: Safe (Blue)
    case 2:  setStatusRGB(0,  22, 16); break; // Mode 2: Smooth (Mint)
    case 3:  setStatusRGB(0,  24,  4); break; // Mode 3: Standard (Green)
    case 4:  setStatusRGB(26, 12,  0); break; // Mode 4: Track (Amber)
    case 5:  setStatusRGB(26,  2,  6); break; // Mode 5: Expert (Red)
    default: setStatusRGB(0,  24,  4); break;
  }
}

void blinkLEDWarning(int count, int on_ms, uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < count; i++) {
    setStatusRGB(r, g, b);
    delay(on_ms);
    setStatusRGB(0, 0, 0);
    delay(on_ms);
  }
}

void calibrateGyroOffset(bool from_boot) {
  if (!bmi.isPresent()) {
    Serial.println(F("[GYRO] Skipping calibration: BMI160 offline."));
    return;
  }

  constexpr int     SAMPLES            = 300;
  constexpr int16_t STILLNESS_MAX_SPAN = 180; // ~2.74 deg/s p-p at +/-500 dps

  while (true) {
    Serial.println(F("[GYRO] Calibrating BMI160 Zero-Offset... Keep car still!"));
    int16_t center_us = SERVO_NATIVE_CENTER + active_cfg.servo_trim;
    servo.writeUs(center_us);

    int32_t sum_z = 0;
    int16_t min_z = 32767;
    int16_t max_z = -32768;
    bool    i2c_ok = true;

    for (int i = 0; i < SAMPLES; i++) {
      int16_t z = 0;
      if (!bmi.readGyroZRaw(z)) {
        i2c_ok = false;
        break;
      }
      sum_z += z;
      if (z < min_z) min_z = z;
      if (z > max_z) max_z = z;
      if (i % 20 < 10) setStatusRGB(0, 24, 28); else setStatusRGB(0, 0, 0); // Cyan blink
      delay(3); // ~0.9s total, yields cleanly to FreeRTOS/BLE watchdog
    }

    if (!i2c_ok) {
      Serial.println(F("[GYRO] Calibration aborted: BMI160 I2C read failed."));
      blinkLEDWarning(4, 60, 40, 0, 0);
      return;
    }

    int32_t span = (int32_t)max_z - (int32_t)min_z;
    if (span <= STILLNESS_MAX_SPAN) {
      gyro_z_offset    = (float)sum_z / (float)SAMPLES;
      last_valid_raw_z = (int16_t)(gyro_z_offset + (gyro_z_offset >= 0.0f ? 0.5f : -0.5f));
      DriftControl::reset(ctrlState, center_us);
      showProfileRGB(active_cfg.profile);
      Serial.printf("[GYRO] BMI160 Offset: %.2f LSB (span=%ld LSB)\n",
                    gyro_z_offset, (long)span);
      return;
    }

    Serial.printf("[GYRO] Car moved during calibration (span=%ld LSB).\n", (long)span);
    blinkLEDWarning(3, 50, 32, 20, 0); // Yellow/Orange blink: car moved

    if (!from_boot) {
      // Preserve existing valid offset during field recalibration failure
      return;
    }
    delay(250);
  }
}

// ============================================================================
// DETERMINISTIC 400 Hz CONTROL TICK
// ============================================================================
void runControlTick(float dt) {
  const int16_t center_us = SERVO_NATIVE_CENTER + active_cfg.servo_trim;

  // 1. Failsafe: RC CH1 signal lost > 200 ms -> center servo cleanly
  if (RCInput::isSignalLost()) {
    DriftControl::reset(ctrlState, center_us);
    servo.writeUs(center_us);
    BLETuner::setDrivingState(false);
    if ((millis() / 200UL) % 2UL == 0UL) setStatusRGB(30, 22, 0); else setStatusRGB(0, 0, 0); // Yellow blink
    return;
  }

  const int16_t ch1 = RCInput::getCH1();

  // 2. Non-blocking 1 Hz PMU health watchdog & fast 2-byte Z-axis read
  bmi.pollHealth(millis());
  int16_t raw_z = last_valid_raw_z;
  bool read_ok = bmi.readGyroZRaw(raw_z);
  if (read_ok) {
    last_valid_raw_z = raw_z;
  }

  // 3. Sensor Fault Pass-Through (>= 3 consecutive I2C errors or sensor absent)
  if (!bmi.isPresent() || bmi.isFault()) {
    float out_us = DriftControl::stepPassThrough(ctrlState, active_cfg, ch1);
    servo.writeUs(out_us);
    BLETuner::setDrivingState(abs(ch1 - 1500) > 25);
    if ((millis() / 80UL) % 2UL == 0UL) setStatusRGB(40, 0, 0); else setStatusRGB(0, 0, 0); // Fast Red blink
    return;
  }

  // Normal operation: show active Driving Profile color (cached, 0 RMT overhead when steady)
  showProfileRGB(active_cfg.profile);

  // 4. Convert LSB to deg/s (±500 dps -> 65.6 LSB/(deg/s))
  float raw_dps = ((float)last_valid_raw_z - gyro_z_offset) / BMI160Driver::LSB_PER_DPS;

  // 5. Dual-Mode (Normal Rate CH3- / Smooth Drift AVCS CH3+) Step & 14-Bit Servo Output
  DriftControl::Input in{};
  in.raw_gyro_dps = raw_dps;
  in.ch1_pwm      = ch1;
  in.ch3_gain     = RCInput::getCH3Gain();
  in.avcs_mode    = RCInput::isCH3AvcsMode();

  float servo_cmd_us = DriftControl::step(ctrlState, active_cfg, in, dt);
  servo.writeUs(servo_cmd_us);

  // 6. Update Driving Guard snapshot for BLE write protection
  bool driving_now = (fabsf(ctrlState.filtered_p) > 5.0f) || (abs(ch1 - 1500) > 25);
  BLETuner::setDrivingState(driving_now);
}

// ============================================================================
// OFFLINE BUTTON SETUP MODE (BOOT GPIO 9)
// ============================================================================
void blinkSetupLED() {
  uint32_t now = millis();
  if (currentState == STATE_SET_LEFT_LIMIT) {
    if ((now / 400UL) % 2UL == 0UL) setStatusRGB(24, 0, 28); else setStatusRGB(0, 0, 0); // Slow Purple
  } else if (currentState == STATE_SET_RIGHT_LIMIT) {
    if ((now / 120UL) % 2UL == 0UL) setStatusRGB(24, 0, 28); else setStatusRGB(0, 0, 0); // Fast Purple
  }
}

void runSetupMode() {
  const int16_t center_us = SERVO_NATIVE_CENTER + active_cfg.servo_trim;
  const int16_t ch1       = RCInput::getCH1();

  if (currentState == STATE_SET_LEFT_LIMIT || currentState == STATE_SET_RIGHT_LIMIT) {
    blinkSetupLED();
    int16_t live_pos = constrain((int16_t)(center_us + (ch1 - 1500)), (int16_t)800, (int16_t)2200);
    servo.writeUs(live_pos);
  } else if (currentState == STATE_SET_REVERSE) {
    if (ch1 > 1600) {
      temp_reverse = true;
      setStatusRGB(32, 0, 0); // Red = Reversed
    } else if (ch1 < 1400) {
      temp_reverse = false;
      setStatusRGB(0, 28, 6); // Green = Normal
    }
    servo.writeUs(center_us);
  }
}

void handleButton() {
  bool pressed = (digitalRead(PIN_BUTTON) == LOW);
  if (pressed && !is_btn_pressed) {
    is_btn_pressed = true;
    btn_press_ms   = millis();
    return;
  }
  if (pressed || !is_btn_pressed) return;

  is_btn_pressed = false;
  uint32_t dur   = millis() - btn_press_ms;

  const int16_t center_us = SERVO_NATIVE_CENTER + active_cfg.servo_trim;
  const int16_t ch1       = RCInput::getCH1();
  const int16_t live_pos  = constrain((int16_t)(center_us + (ch1 - 1500)), (int16_t)800, (int16_t)2200);

  if (currentState == STATE_NORMAL) {
    if (dur > 6000UL) {
      // Hold > 6s: Reset Tuning PIN to 1616
      strlcpy(active_pin, DEFAULT_TUNING_PIN, sizeof(active_pin));
      BLETuner::syncFromMain(active_cfg, active_pin);
      pending_save = true;
      blinkLEDWarning(4, 90);
      last_control_us = micros();
    } else if (dur > 2000UL) {
      // Hold 2..6s: Enter Offline EPA / Direction Setup (only if RC signal present)
      if (RCInput::isSignalLost()) {
        blinkLEDWarning(3, 70, 32, 20, 0);
        last_control_us = micros();
      } else {
        currentState = STATE_SET_LEFT_LIMIT;
      }
    } else if (dur > 50UL && dur < 800UL) {
      // Short Press: Field Zero-Gyro Recalibration
      pending_calibrate = true;
    }
  } else if (currentState == STATE_SET_LEFT_LIMIT && dur > 50UL && dur < 1000UL) {
    active_cfg.limit_left = live_pos;
    configStore.save(active_cfg, active_pin);
    BLETuner::syncFromMain(active_cfg, active_pin);
    currentState = STATE_SET_RIGHT_LIMIT;
  } else if (currentState == STATE_SET_RIGHT_LIMIT && dur > 50UL && dur < 1000UL) {
    active_cfg.limit_right = live_pos;
    configStore.save(active_cfg, active_pin);
    BLETuner::syncFromMain(active_cfg, active_pin);
    temp_reverse = active_cfg.is_reversed;
    currentState = STATE_SET_REVERSE;
  } else if (currentState == STATE_SET_REVERSE && dur > 50UL && dur < 1000UL) {
    active_cfg.is_reversed = temp_reverse;
    configStore.save(active_cfg, active_pin);
    BLETuner::syncFromMain(active_cfg, active_pin);
    setStatusRGB(0, 32, 16);
    delay(600);
    showProfileRGB(active_cfg.profile);
    DriftControl::reset(ctrlState, center_us);
    last_control_us = micros();
    currentState = STATE_NORMAL;
  }
}

// ============================================================================
// OPTIONAL SELF-TEST SUITE (#define SELFTEST)
// ============================================================================
#ifdef SELFTEST
void runSelfTest() {
  Serial.println(F("[SELFTEST] Running BMI160 BLE & Control checks..."));
  GyroConfig backup_cfg = active_cfg;
  char backup_pin[9];
  strlcpy(backup_pin, active_pin, sizeof(backup_pin));
  bool pass = true;

  // 1. Valid write sets profile while preserving user damping, ratio & sensitivity
  BLETuner::setDrivingState(false);
  BLETuner::parseAndStageCommand("{\"pin\":\"1616\",\"damp\":52,\"st_prio\":64,\"sens\":37.5}");
  BLETuner::pollMailbox(active_cfg, active_pin, sizeof(active_pin));
  BLETuner::parseAndStageCommand("{\"pin\":\"1616\",\"prof\":4}");
  BLETuner::pollMailbox(active_cfg, active_pin, sizeof(active_pin));
  if (active_cfg.profile != 4 || active_cfg.damping != 52 ||
      active_cfg.st_priority != 64 || active_cfg.sensitivity_x10 != 375) {
    pass = false;
  }

  // 2. Wrong PIN must be rejected
  BLETuner::parseAndStageCommand("{\"pin\":\"0000\",\"prof\":1,\"rev\":true}");
  BLETuner::pollMailbox(active_cfg, active_pin, sizeof(active_pin));
  if (active_cfg.profile != 4) pass = false;

  // 3. Driving Guard must reject writes while moving
  BLETuner::setDrivingState(true);
  BLETuner::parseAndStageCommand("{\"pin\":\"1616\",\"prof\":1}");
  BLETuner::pollMailbox(active_cfg, active_pin, sizeof(active_pin));
  if (active_cfg.profile != 4) pass = false;
  BLETuner::setDrivingState(false);

  // 4. Out-of-range clamping
  BLETuner::parseAndStageCommand("{\"pin\":\"1616\",\"prof\":99,\"damp\":250,\"lim_l\":100,\"lim_r\":5000}");
  BLETuner::pollMailbox(active_cfg, active_pin, sizeof(active_pin));
  if (active_cfg.profile != 5 || active_cfg.damping != 100 ||
      active_cfg.limit_left != 800 || active_cfg.limit_right != 2200) {
    pass = false;
  }

  active_cfg = backup_cfg;
  strlcpy(active_pin, backup_pin, sizeof(active_pin));
  BLETuner::syncFromMain(active_cfg, active_pin);
  pending_save = false;
  pending_pwm_reinit = false;
  Serial.printf("[SELFTEST] Result: %s\n", pass ? "PASS" : "FAIL");
}
#endif

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  // 1. Thermal & Power Management: 80 MHz CPU clock
  setCpuFrequencyMhz(80);

  Serial.begin(115200);
  delay(200);
  Serial.println(F("\n================================================="));
  Serial.printf(" 16WORKs Drift Gyro - BMI160 Edition (V%s)\n", FW_VERSION);
  Serial.println(F("================================================="));

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  setStatusRGB(0, 0, 0);

  // 2. Load isolated NVS config ("gyro_bmi")
  configStore.begin();
  configStore.load(active_cfg, active_pin, sizeof(active_pin));

  // 3. Initialize Servo PWM (333 Hz AFRC / 50 Hz) & center wheels
  servo.begin(active_cfg.servo_freq);
  const int16_t center_us = SERVO_NATIVE_CENTER + active_cfg.servo_trim;
  DriftControl::reset(ctrlState, center_us);
  servo.writeUs(center_us);
  delay(50); // Let BEC rail stabilize after servo centers

  // 4. Initialize Bosch BMI160 over I2C (up to 3 retries against BEC power-on dip)
  for (int attempt = 0; attempt < 3; attempt++) {
    if (bmi.begin(PIN_I2C_SDA, PIN_I2C_SCL)) break;
    delay(100);
  }

  // 5. Attach Integer-Only RC Receiver Interrupts
  RCInput::begin();

  // 6. Start BLE 5.0 Web Bluetooth Tuner (+3 dBm, "16WORKs-BMI-XXXX")
  BLETuner::begin(active_cfg, active_pin);

#ifdef SELFTEST
  runSelfTest();
#endif

  // 7. Boot Stillness Calibration
  calibrateGyroOffset(true);

  last_control_us = micros();
  currentState    = STATE_NORMAL;
}

// ============================================================================
// MAIN LOOP (Deterministic 400 Hz = 2500 µs)
// ============================================================================
void loop() {
  // 1. Poll thread-safe BLE mailbox BETWEEN control ticks (zero mid-step mutation)
  BLETuner::MailboxEvents ev = BLETuner::pollMailbox(active_cfg, active_pin, sizeof(active_pin));
  if (ev.save_requested)    pending_save       = true;
  if (ev.cal_requested)     pending_calibrate  = true;
  if (ev.pwm_reinit_needed) pending_pwm_reinit = true;

  // 2. Re-attach LEDC PWM only when frequency changed
  if (pending_pwm_reinit) {
    pending_pwm_reinit = false;
    servo.begin(active_cfg.servo_freq);
    servo.writeUs(SERVO_NATIVE_CENTER + active_cfg.servo_trim);
    last_control_us = micros();
  }

  // 3. Idle-only rate-limited NVS save (avoids flash cache stall during driving)
  if (pending_save && (millis() - last_nvs_save_ms >= 300UL)) {
    bool stationary = (fabsf(ctrlState.filtered_p) <= 5.0f) &&
                      (abs(RCInput::getCH1() - 1500) <= 25);
    if (stationary) {
      pending_save     = false;
      last_nvs_save_ms = millis();
      configStore.save(active_cfg, active_pin);
      ctrlState.prev_rate_d = ctrlState.filtered_p;
      last_control_us = micros();
    }
  }

  // 4. Field Zero-Gyro Calibration (only when stationary)
  if (pending_calibrate) {
    pending_calibrate = false;
    if (fabsf(ctrlState.filtered_p) > 5.0f || abs(RCInput::getCH1() - 1500) > 25) {
      Serial.println(F("[GYRO] Calibration ignored: car is moving/steering."));
      blinkLEDWarning(2, 50);
    } else {
      calibrateGyroOffset(false);
    }
    last_control_us = micros();
  }

  // 5. Deterministic 400 Hz Scheduler
  uint32_t now_us     = micros();
  uint32_t elapsed_us = (uint32_t)(now_us - last_control_us);

  if (elapsed_us >= CONTROL_PERIOD_US) {
    float dt = (float)elapsed_us / 1000000.0f;
    last_control_us = now_us;

    RCInput::update(now_us);
    handleButton();

    if (currentState == STATE_NORMAL) {
      runControlTick(dt);
    } else {
      runSetupMode();
    }

    // 6. Send BLE Telemetry AFTER writeServo (~8 Hz / 125 ms) so RF never jitters PWM
    if (BLETuner::isConnected() && (millis() - last_ble_notify_ms >= 125UL)) {
      last_ble_notify_ms = millis();
      BLETuner::TelemetryData t{};
      t.ch1_us       = RCInput::getCH1();
      t.ch3_us       = RCInput::getCH3();
      t.servo_us     = servo.lastUs();
      t.gyro_dps     = ctrlState.filtered_p;
      t.gain         = RCInput::getCH3Gain();
      t.profile      = active_cfg.profile;
      t.servo_trim   = active_cfg.servo_trim;
      t.i2c_errors   = bmi.totalErrors();
      t.sensor_fault = (!bmi.isPresent() || bmi.isFault());
      t.avcs_mode    = RCInput::isCH3AvcsMode();
      BLETuner::notifyTelemetry(t);
    }
  } else {
    uint32_t remain_us = CONTROL_PERIOD_US - elapsed_us;
    if (remain_us > 1300UL) {
      delay(1); // Yield cleanly to BLE FreeRTOS task & reduce heat
    } else {
      yield();
    }
  }
}
