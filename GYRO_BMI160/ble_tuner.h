#pragma once

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <string.h>
#include "config.h"

// ============================================================================
// BLE 5.0 WEB BLUETOOTH TUNER (Thread-Safe Double-Buffered Mailbox)
// - Dedicated UUIDs ("16b00001-...") & Name ("16WORKs-BMI-XXXX") -> zero
//   collision with legacy MPU6050 V3.4 ("16a00001-..." / "16WORKs-GYRO-XXXX").
// - BLE callbacks NEVER touch active_cfg or NVS flash directly; they validate
//   and post into a spinlock-protected mailbox polled safely by loop().
// ============================================================================
namespace BLETuner {

// Distinct BMI160 Edition UUIDs
static constexpr const char* SERVICE_UUID     = "16b00001-7e10-4b5a-9c3d-160000000001";
static constexpr const char* CHAR_STATUS_UUID = "16b00002-7e10-4b5a-9c3d-160000000002";
static constexpr const char* CHAR_CONFIG_UUID = "16b00003-7e10-4b5a-9c3d-160000000003";

struct TelemetryData {
  int16_t  ch1_us;
  int16_t  ch3_us;
  int16_t  servo_us;
  float    gyro_dps;
  float    gain;
  uint8_t  profile;
  int16_t  servo_trim;
  uint32_t i2c_errors;
  bool     sensor_fault;
  bool     avcs_mode;
};

struct MailboxEvents {
  bool cfg_updated;
  bool save_requested;
  bool cal_requested;
  bool pwm_reinit_needed;
};

static portMUX_TYPE s_ble_mux = portMUX_INITIALIZER_UNLOCKED;

static BLEServer*         s_server      = nullptr;
static BLECharacteristic* s_status_char = nullptr;
static BLECharacteristic* s_config_char = nullptr;
static volatile bool      s_connected   = false;

// Spinlock-protected mailbox shared between BLE task & main loop
static GyroConfig s_staged_cfg{};
static char       s_staged_pin[9]   = "1616";
static uint16_t   s_accept_seq      = 0;
static bool       s_is_driving      = false;
static bool       s_cfg_dirty       = false;
static bool       s_save_req        = false;
static bool       s_cal_req         = false;
static bool       s_pwm_reinit_req  = false;

// ---- Safe JSON Extraction Helpers ----
static bool extractJsonString(const String& body, const char* key, String& out) {
  int k_idx = body.indexOf(key);
  if (k_idx == -1) return false;
  int q1 = body.indexOf('"', k_idx + (int)strlen(key));
  if (q1 == -1) return false;
  int q2 = body.indexOf('"', q1 + 1);
  if (q2 == -1) return false;
  out = body.substring(q1 + 1, q2);
  return true;
}

static bool extractJsonInt(const String& body, const char* key, int& out) {
  int k_idx = body.indexOf(key);
  if (k_idx == -1) return false;
  int pos = k_idx + (int)strlen(key);
  while (pos < (int)body.length() && (body[pos] == ' ' || body[pos] == '\t')) pos++;
  if (pos >= (int)body.length()) return false;
  char c = body[pos];
  if (c != '-' && c != '+' && (c < '0' || c > '9')) return false;
  out = body.substring(pos).toInt();
  return true;
}

static bool extractJsonFloat(const String& body, const char* key, float& out) {
  int k_idx = body.indexOf(key);
  if (k_idx == -1) return false;
  int pos = k_idx + (int)strlen(key);
  while (pos < (int)body.length() && (body[pos] == ' ' || body[pos] == '\t')) pos++;
  if (pos >= (int)body.length()) return false;
  char c = body[pos];
  if (c != '-' && c != '+' && c != '.' && (c < '0' || c > '9')) return false;
  float v = body.substring(pos).toFloat();
  if (!isfinite(v)) return false;
  out = v;
  return true;
}

static bool extractJsonBool(const String& body, const char* key, bool& out) {
  int k_idx = body.indexOf(key);
  if (k_idx == -1) return false;
  String sub = body.substring(k_idx + (int)strlen(key));
  sub.trim();
  if (sub.startsWith("true") || sub.startsWith("1")) {
    out = true;
    return true;
  }
  if (sub.startsWith("false") || sub.startsWith("0")) {
    out = false;
    return true;
  }
  return false;
}

// Parse & stage BLE write command (thread-safe; callable from BLE callback or SELFTEST)
inline bool parseAndStageCommand(const String& body) {
  // 1. Driving Guard snapshot check
  bool driving = false;
  char current_pin[9];
  portENTER_CRITICAL(&s_ble_mux);
  driving = s_is_driving;
  strlcpy(current_pin, s_staged_pin, sizeof(current_pin));
  portEXIT_CRITICAL(&s_ble_mux);

  if (driving) {
    Serial.println(F("[BLE] Rejected write: car is moving/steering."));
    return false;
  }

  // 2. Tuning PIN Guard
  String rx_pin;
  if (!extractJsonString(body, "\"pin\":", rx_pin) || rx_pin != current_pin) {
    Serial.println(F("[BLE] Rejected write: invalid or missing PIN."));
    return false;
  }

  // 3. Work on a local copy of staged config (no partial writes!)
  GyroConfig next_cfg;
  char next_pin[9];
  portENTER_CRITICAL(&s_ble_mux);
  next_cfg = s_staged_cfg;
  strlcpy(next_pin, s_staged_pin, sizeof(next_pin));
  portEXIT_CRITICAL(&s_ble_mux);

  bool dirty = false;
  bool save_req = false;
  bool cal_req = false;
  bool pwm_reinit = false;

  // 3a. Change PIN command
  String new_pin;
  if (extractJsonString(body, "\"new_pin\":", new_pin)) {
    new_pin.trim();
    if (new_pin.length() >= 4 && new_pin.length() <= 8) {
      new_pin.toCharArray(next_pin, sizeof(next_pin));
      dirty = true;
      save_req = true;
    } else {
      return false;
    }
  } else if (body.indexOf("\"cmd\":\"cal\"") != -1) {
    // 3b. Zero Gyro Calibration
    cal_req = true;
  } else if (body.indexOf("\"cmd\":\"reset\"") != -1) {
    // 3c. Reset Tuning Defaults (preserves mechanical EPA / Trim / Dir / Freq)
    loadTuningDefaults(next_cfg);
    dirty = true;
    save_req = true;
  } else if (body.indexOf("\"cmd\":\"trim\"") != -1) {
    // 3d. Live Sub-Trim preview (updates RAM immediately, no flash wear)
    int val = 0;
    if (extractJsonInt(body, "\"val\":", val)) {
      next_cfg.servo_trim = (int16_t)constrain(val, -150, 150);
      dirty = true;
      save_req = false;
    }
  } else {
    // 3e. Standard Config Update (changing "prof" preserves user Ratio / Damping / Sensitivity!)
    int v = 0;
    float fv = 0.0f;
    bool b = false;
    bool any_field = false;
    bool preview_only = (body.indexOf("\"cmd\":\"preview\"") != -1);

    if (extractJsonInt(body, "\"prof\":", v)) {
      next_cfg.profile = (uint8_t)constrain(v, 1, 5);
      any_field = true;
    }
    if (extractJsonInt(body, "\"damp\":", v)) {
      next_cfg.damping = (uint8_t)constrain(v, 0, 100);
      any_field = true;
    }
    if (extractJsonInt(body, "\"st_prio\":", v)) {
      next_cfg.st_priority = (uint8_t)constrain(v, 0, 100);
      any_field = true;
    }
    if (extractJsonFloat(body, "\"sens\":", fv)) {
      int s10 = (int)lroundf(fv * 10.0f);
      next_cfg.sensitivity_x10 = (uint16_t)constrain(s10, 0, 1000);
      any_field = true;
    }
    if (extractJsonInt(body, "\"lim_l\":", v)) {
      next_cfg.limit_left = (int16_t)constrain(v, 800, 2200);
      any_field = true;
    }
    if (extractJsonInt(body, "\"lim_r\":", v)) {
      next_cfg.limit_right = (int16_t)constrain(v, 800, 2200);
      any_field = true;
    }
    if (extractJsonInt(body, "\"trim\":", v)) {
      next_cfg.servo_trim = (int16_t)constrain(v, -150, 150);
      any_field = true;
    }
    if (extractJsonInt(body, "\"freq\":", v)) {
      uint16_t old_freq = next_cfg.servo_freq;
      next_cfg.servo_freq = (v == 50) ? 50 : 333;
      if (old_freq != next_cfg.servo_freq) pwm_reinit = true;
      any_field = true;
    }
    if (extractJsonBool(body, "\"rev\":", b)) {
      next_cfg.is_reversed = b;
      any_field = true;
    }

    if (!any_field) return false;
    sanitizeConfig(next_cfg);
    dirty = true;
    save_req = !preview_only;
  }

  // 4. Commit atomically into mailbox & increment accepted-command sequence
  portENTER_CRITICAL(&s_ble_mux);
  s_accept_seq++;
  if (dirty) {
    s_staged_cfg = next_cfg;
    strlcpy(s_staged_pin, next_pin, sizeof(s_staged_pin));
  }
  s_cfg_dirty = true; // Refresh published config (including updated seq) on next poll
  if (save_req)   s_save_req = true;
  if (cal_req)    s_cal_req = true;
  if (pwm_reinit) s_pwm_reinit_req = true;
  portEXIT_CRITICAL(&s_ble_mux);

  return true;
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    (void)s;
    s_connected = true;
    Serial.println(F("[BLE] Client Connected."));
  }
  void onDisconnect(BLEServer* s) override {
    (void)s;
    s_connected = false;
    Serial.println(F("[BLE] Client Disconnected -> Restarting Advertising."));
    BLEDevice::startAdvertising();
  }
};

class ConfigCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String body = pChar->getValue(); // ESP32 Core 3.x returns Arduino String
    if (body.length() > 0) {
      parseAndStageCommand(body);
    }
  }
};

inline void publishConfig(const GyroConfig& cfg) {
  if (!s_config_char) return;
  uint16_t seq_snap = 0;
  portENTER_CRITICAL(&s_ble_mux);
  seq_snap = s_accept_seq;
  portEXIT_CRITICAL(&s_ble_mux);

  char json[232];
  snprintf(json, sizeof(json),
    "{\"fw\":\"%s\",\"seq\":%u,\"prof\":%u,\"damp\":%u,\"st_prio\":%u,\"sens\":%.1f,"
    "\"lim_l\":%d,\"lim_r\":%d,\"trim\":%d,\"freq\":%u,\"rev\":%s}",
    FW_VERSION, (unsigned)seq_snap,
    (unsigned)cfg.profile, (unsigned)cfg.damping, (unsigned)cfg.st_priority,
    (float)cfg.sensitivity_x10 / 10.0f,
    (int)cfg.limit_left, (int)cfg.limit_right, (int)cfg.servo_trim,
    (unsigned)cfg.servo_freq, cfg.is_reversed ? "true" : "false");
  s_config_char->setValue((uint8_t*)json, strlen(json));
}

// Sync mailbox when main loop changes config locally (boot / button setup / PIN reset)
inline void syncFromMain(const GyroConfig& cfg, const char* pin_str) {
  portENTER_CRITICAL(&s_ble_mux);
  s_staged_cfg = cfg;
  strlcpy(s_staged_pin, pin_str, sizeof(s_staged_pin));
  portEXIT_CRITICAL(&s_ble_mux);
  publishConfig(cfg);
}

inline void setDrivingState(bool is_driving) {
  portENTER_CRITICAL(&s_ble_mux);
  s_is_driving = is_driving;
  portEXIT_CRITICAL(&s_ble_mux);
}

// Called safely at the top of main loop() between control steps
inline MailboxEvents pollMailbox(GyroConfig& active_cfg, char* active_pin, size_t pin_sz) {
  MailboxEvents ev = {false, false, false, false};

  portENTER_CRITICAL(&s_ble_mux);
  if (s_cfg_dirty) {
    active_cfg = s_staged_cfg;
    strlcpy(active_pin, s_staged_pin, pin_sz);
    s_cfg_dirty = false;
    ev.cfg_updated = true;
  }
  if (s_save_req) {
    s_save_req = false;
    ev.save_requested = true;
  }
  if (s_cal_req) {
    s_cal_req = false;
    ev.cal_requested = true;
  }
  if (s_pwm_reinit_req) {
    s_pwm_reinit_req = false;
    ev.pwm_reinit_needed = true;
  }
  portEXIT_CRITICAL(&s_ble_mux);

  if (ev.cfg_updated) {
    publishConfig(active_cfg);
  }
  return ev;
}

inline void notifyTelemetry(const TelemetryData& t) {
  if (!s_connected || !s_status_char) return;
  float disp_gyro = (fabsf(t.gyro_dps) < 0.05f) ? 0.0f : t.gyro_dps;

  char json[208];
  snprintf(json, sizeof(json),
    "{\"ch1\":%d,\"ch3\":%d,\"servo\":%d,\"gyro\":%.2f,\"gain\":%.2f,"
    "\"prof\":%u,\"trim\":%d,\"i2c_err\":%lu,\"fault\":%d,\"avcs\":%d}",
    (int)t.ch1_us, (int)t.ch3_us, (int)t.servo_us,
    disp_gyro, t.gain,
    (unsigned)t.profile, (int)t.servo_trim,
    (unsigned long)t.i2c_errors, t.sensor_fault ? 1 : 0, t.avcs_mode ? 1 : 0);
  s_status_char->setValue((uint8_t*)json, strlen(json));
  s_status_char->notify();
}

inline bool isConnected() { return s_connected; }

inline void begin(const GyroConfig& initial_cfg, const char* initial_pin) {
  portENTER_CRITICAL(&s_ble_mux);
  s_staged_cfg = initial_cfg;
  strlcpy(s_staged_pin, initial_pin, sizeof(s_staged_pin));
  s_accept_seq = 0;
  s_is_driving = false;
  s_cfg_dirty = false;
  s_save_req = false;
  s_cal_req = false;
  s_pwm_reinit_req = false;
  portEXIT_CRITICAL(&s_ble_mux);

  char ble_name[24];
  snprintf(ble_name, sizeof(ble_name), "16WORKs-BMI-%04X",
           (uint16_t)(ESP.getEfuseMac() >> 32));

  BLEDevice::init(ble_name);
  BLEDevice::setMTU(517);
  BLEDevice::setPower(ESP_PWR_LVL_P3, ESP_BLE_PWR_TYPE_DEFAULT); // +3 dBm
  BLEDevice::setPower(ESP_PWR_LVL_P3, ESP_BLE_PWR_TYPE_ADV);

  s_server = BLEDevice::createServer();
  s_server->setCallbacks(new ServerCallbacks());

  BLEService* pService = s_server->createService(SERVICE_UUID);

  s_status_char = pService->createCharacteristic(
    CHAR_STATUS_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );

  s_config_char = pService->createCharacteristic(
    CHAR_CONFIG_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  s_config_char->setCallbacks(new ConfigCallbacks());

  publishConfig(initial_cfg);
  pService->start();

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x0C); // 15 ms (iOS/Android field stability)
  pAdv->setMaxPreferred(0x18); // 30 ms
  BLEDevice::startAdvertising();

  Serial.printf("[BLE] Advertising Started: %s (+3 dBm)\n", ble_name);
}

} // namespace BLETuner
