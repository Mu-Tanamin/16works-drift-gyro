#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>

// ============================================================================
// 1. HARDWARE PINOUT & INVARIANTS (ESP32-C3 Super Mini)
// ============================================================================
constexpr int PIN_CH1_IN    = 2;   // Steering Input (RC Receiver CH1)
constexpr int PIN_CH3_IN    = 3;   // Gyro Gain Input (RC Receiver CH3)
constexpr int PIN_SERVO_OUT = 4;   // Steering Servo Signal (AFRC D2114TG-S)
constexpr int PIN_I2C_SDA   = 6;   // BMI160 I2C SDA
constexpr int PIN_I2C_SCL   = 7;   // BMI160 I2C SCL
constexpr int PIN_LED       = 8;   // On-board Blue LED (Active LOW)
constexpr int PIN_BUTTON    = 9;   // On-board BOOT Button (Active LOW)

constexpr uint32_t I2C_CLOCK_HZ          = 400000UL;
constexpr uint16_t I2C_TIMEOUT_MS        = 2;
constexpr uint32_t CONTROL_PERIOD_US     = 2500UL;  // Deterministic 400 Hz Control Loop
constexpr int16_t  SERVO_NATIVE_CENTER   = 1520;    // AFRC D2114TG-S native center (µs)
constexpr uint8_t  SERVO_TIMER_RES_BITS  = 14;
constexpr uint32_t SERVO_MAX_DUTY        = (1UL << SERVO_TIMER_RES_BITS) - 1UL;

constexpr const char* FW_VERSION         = "4.3-BMI160";
constexpr const char* NVS_NAMESPACE      = "gyro_bmi";  // Isolated from legacy "gyro_pro"
constexpr const char* DEFAULT_TUNING_PIN = "1616";
constexpr int         CONFIG_SCHEMA_VER  = 2;

// ============================================================================
// 2. USER & MECHANICAL CONFIGURATION (AG-4 Style: 4 Tuning + 5 Chassis Setup)
// ============================================================================
struct GyroConfig {
  // User Tuning (4 AG-4 Gen 2 style controls; CH3 on TX = 0%..100% live gain)
  uint8_t  profile;          // 1..5 (Mode 1=Safe .. Mode 5=Expert)
  uint8_t  damping;          // 0..100 (Gyro Damping: higher = calmer/anti-wobble)
  uint8_t  st_priority;      // 0..100 (Steering Ratio: higher = more driver authority)
  uint16_t sensitivity_x10;  // 0..1000 -> 0.0..100.0 (50.0 = 1.00x nominal gain)

  // Mechanical Setup (set once on the separate EPA & Setup page)
  int16_t  limit_left;       // 800..2200 µs
  int16_t  limit_right;      // 800..2200 µs
  int16_t  servo_trim;       // -150..+150 µs (Direct Steering Sub-Trim)
  uint16_t servo_freq;       // 333 Hz (AFRC) or 50 Hz (Standard)
  bool     is_reversed;      // Invert gyro counter-steer direction
};

// ============================================================================
// 3. 5 BUILT-IN DRIVING PROFILES (ARK EDGE AG-4 Gen 2 Inspired)
//    Internal P / D / Curve / Asymmetric Slew are co-tuned so they never fight.
// ============================================================================
struct ProfileSpec {
  const char* name;
  float base_p;            // Base proportional authority (µs per deg/s at CH3=100%)
  float base_d;            // Band-limited predictive D gain (µs per deg/s^2)
  float base_i;            // Drift-Tuned AVCS heading-hold gain (µs per held deg, CH3+ only)
  float expo;              // Center-softening curve blend (0.0=Linear .. 0.45=Smooth)
  float snap_us_s;         // Asymmetric slew: snap into counter-steer (µs/s)
  float return_us_s;       // Asymmetric slew: max return velocity ceiling (µs/s)
  float return_smooth_hz;  // Hydraulic soft-landing return bandwidth (Hz)
  float d_max_us;          // Soft-clamp ceiling on predictive D kick (µs)
  float avcs_max_deg;      // Anti-windup heading clamp in AVCS mode (deg)
  float avcs_washout;      // Progressive driver steering washout speed (1/s)
};

constexpr ProfileSpec DRIFT_PROFILES[5] = {
  // Mode 1: SAFE — Strongest rear lock-in, plush hydraulic return
  { "SAFE",     3.00f, 0.030f, 5.50f, 0.15f, 5200.0f, 3000.0f, 4.2f, 110.0f, 35.0f,  9.0f },
  // Mode 2: SMOOTH — Silkiest scale-style sweeping transitions & return
  { "SMOOTH",   2.65f, 0.018f, 4.20f, 0.40f, 4200.0f, 2500.0f, 3.6f,  90.0f, 30.0f, 11.0f },
  // Mode 3: STANDARD — Balanced DasMikro-like fluid return & crisp catch
  { "STANDARD", 2.65f, 0.024f, 4.80f, 0.25f, 5000.0f, 3100.0f, 4.8f, 105.0f, 32.0f, 12.0f },
  // Mode 4: TRACK — Fast, connected return for tight technical transitions
  { "TRACK",    2.50f, 0.028f, 4.40f, 0.12f, 6500.0f, 4200.0f, 6.5f, 120.0f, 28.0f, 15.0f },
  // Mode 5: EXPERT — Direct, rapid feathered return with light AVCS assist
  { "EXPERT",   2.25f, 0.012f, 3.20f, 0.05f, 7800.0f, 5400.0f, 8.5f,  85.0f, 24.0f, 18.0f }
};

inline const ProfileSpec& getProfileSpec(uint8_t profile_num) {
  uint8_t idx = (profile_num >= 1 && profile_num <= 5) ? (profile_num - 1) : 2;
  return DRIFT_PROFILES[idx];
}

// ============================================================================
// 4. SANITIZATION & DEFAULTS
// ============================================================================
inline void loadTuningDefaults(GyroConfig& c) {
  c.profile         = 3;    // Mode 3: STANDARD
  c.damping         = 50;   // Gyro Damping: 50
  c.st_priority     = 50;   // Steering Ratio: 50
  c.sensitivity_x10 = 500;  // Sensitivity: 50.0 (1.00x nominal)
}

inline void loadMechanicalDefaults(GyroConfig& c) {
  c.limit_left  = 1100;
  c.limit_right = 1900;
  c.servo_trim  = 0;
  c.servo_freq  = 333;
  c.is_reversed = false;
}

inline void sanitizeConfig(GyroConfig& c) {
  if (c.profile < 1 || c.profile > 5) c.profile = 3;
  if (c.damping > 100) c.damping = 100;
  if (c.st_priority > 100) c.st_priority = 100;
  if (c.sensitivity_x10 > 1000) c.sensitivity_x10 = 1000;
  c.servo_trim  = constrain(c.servo_trim, (int16_t)-150, (int16_t)150);
  c.limit_left  = constrain(c.limit_left, (int16_t)800, (int16_t)2200);
  c.limit_right = constrain(c.limit_right, (int16_t)800, (int16_t)2200);
  // Prevent accidental zero-span EPA lockout around center
  if (abs((int)c.limit_right - (int)c.limit_left) < 160) {
    c.limit_left  = 1100;
    c.limit_right = 1900;
  }
  c.servo_freq  = (c.servo_freq == 50) ? 50 : 333;
}

// ============================================================================
// 5. ISOLATED NVS STORAGE ("gyro_bmi" — Never Collides with Legacy "gyro_pro")
// ============================================================================
class ConfigStore {
public:
  void begin() {
    prefs_.begin(NVS_NAMESPACE, false);
  }

  void load(GyroConfig& cfg, char* pin_buf, size_t pin_buf_sz) {
    loadMechanicalDefaults(cfg);
    loadTuningDefaults(cfg);

    String saved_pin = prefs_.getString("pin", DEFAULT_TUNING_PIN);
    if (saved_pin.length() >= 4 && saved_pin.length() <= 8) {
      saved_pin.toCharArray(pin_buf, pin_buf_sz);
    } else {
      strlcpy(pin_buf, DEFAULT_TUNING_PIN, pin_buf_sz);
    }

    int ver = prefs_.getInt("cfg_ver", 0);
    if (ver < CONFIG_SCHEMA_VER) {
      // Preserve any existing mechanical EPA/Trim when upgrading schema
      cfg.limit_left  = (int16_t)prefs_.getShort("lim_l", 1100);
      cfg.limit_right = (int16_t)prefs_.getShort("lim_r", 1900);
      cfg.servo_trim  = (int16_t)prefs_.getShort("trim", 0);
      cfg.servo_freq  = (uint16_t)prefs_.getUShort("freq", 333);
      cfg.is_reversed = prefs_.getBool("rev", false);
      sanitizeConfig(cfg);
      save(cfg, pin_buf);
      return;
    }

    cfg.profile         = (uint8_t)prefs_.getUChar("prof", 3);
    cfg.damping         = (uint8_t)prefs_.getUChar("damp", 50);
    cfg.st_priority     = (uint8_t)prefs_.getUChar("st_prio", 50);
    cfg.sensitivity_x10 = (uint16_t)prefs_.getUShort("sens10", 500);
    cfg.limit_left      = (int16_t)prefs_.getShort("lim_l", 1100);
    cfg.limit_right     = (int16_t)prefs_.getShort("lim_r", 1900);
    cfg.servo_trim      = (int16_t)prefs_.getShort("trim", 0);
    cfg.servo_freq      = (uint16_t)prefs_.getUShort("freq", 333);
    cfg.is_reversed     = prefs_.getBool("rev", false);
    sanitizeConfig(cfg);

    last_saved_cfg_ = cfg;
    strlcpy(last_saved_pin_, pin_buf, sizeof(last_saved_pin_));
    has_cache_ = true;
  }

  bool save(const GyroConfig& cfg, const char* pin_str) {
    if (has_cache_ &&
        memcmp(&cfg, &last_saved_cfg_, sizeof(GyroConfig)) == 0 &&
        strcmp(pin_str, last_saved_pin_) == 0) {
      return false; // No change — skip flash wear & interrupt stall
    }

    prefs_.putInt("cfg_ver", CONFIG_SCHEMA_VER);
    prefs_.putUChar("prof", cfg.profile);
    prefs_.putUChar("damp", cfg.damping);
    prefs_.putUChar("st_prio", cfg.st_priority);
    prefs_.putUShort("sens10", cfg.sensitivity_x10);
    prefs_.putShort("lim_l", cfg.limit_left);
    prefs_.putShort("lim_r", cfg.limit_right);
    prefs_.putShort("trim", cfg.servo_trim);
    prefs_.putUShort("freq", cfg.servo_freq);
    prefs_.putBool("rev", cfg.is_reversed);
    prefs_.putString("pin", pin_str);

    last_saved_cfg_ = cfg;
    strlcpy(last_saved_pin_, pin_str, sizeof(last_saved_pin_));
    has_cache_ = true;
    return true;
  }

private:
  Preferences prefs_;
  GyroConfig  last_saved_cfg_{};
  char        last_saved_pin_[9] = "";
  bool        has_cache_ = false;
};
