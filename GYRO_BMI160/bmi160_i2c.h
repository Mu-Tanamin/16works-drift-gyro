#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// ============================================================================
// BOSCH BMI160 DIRECT I2C DRIVER (Zero External Libraries, Z-Axis Fast Read)
// ============================================================================
class BMI160Driver {
public:
  // BMI160 Register Map
  static constexpr uint8_t ADDR_PRIMARY    = 0x68; // SDO = GND
  static constexpr uint8_t ADDR_SECONDARY  = 0x69; // SDO = VDDIO / floating
  static constexpr uint8_t REG_CHIP_ID     = 0x00; // Expected: 0xD1
  static constexpr uint8_t REG_ERR_REG     = 0x02;
  static constexpr uint8_t REG_PMU_STATUS  = 0x03; // Bits [3:2] = 0b01 -> Gyro Normal
  static constexpr uint8_t REG_GYR_Z_LSB   = 0x10; // Little-Endian: 0x10=LSB, 0x11=MSB
  static constexpr uint8_t REG_GYR_CONF    = 0x42; // [5:4]=bwp, [3:0]=odr
  static constexpr uint8_t REG_GYR_RANGE   = 0x43; // 0x02 = ±500 dps
  static constexpr uint8_t REG_CMD         = 0x7E;

  static constexpr uint8_t CHIP_ID_VAL     = 0xD1;
  static constexpr uint8_t CMD_SOFT_RESET  = 0xB6;
  static constexpr uint8_t CMD_GYR_NORMAL  = 0x15; // Gyro Normal only (Accel stays suspended)

  // GYR_CONF = 0x0B -> gyr_bwp = 0b00 (OSR4), gyr_odr = 0x0B (800 Hz)
  // Bosch Datasheet -3 dB Cutoff = 63.65 Hz (clean HW motor/gear vibration rejection)
  static constexpr uint8_t CONF_800HZ_OSR4 = 0x0B;

  // GYR_RANGE = 0x02 -> ±500 deg/s -> 65.6 LSB / (deg/s)
  static constexpr uint8_t RANGE_500DPS    = 0x02;
  static constexpr float   LSB_PER_DPS     = 65.6f;

  bool begin(int sda_pin, int scl_pin) {
    Wire.begin(sda_pin, scl_pin);
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    present_ = false;
    fault_ = false;
    consecutive_errors_ = 0;
    i2c_addr_ = 0;

    // 1. Auto-detect BMI160 on 0x68 or 0x69
    if (probeAddress(ADDR_PRIMARY)) {
      i2c_addr_ = ADDR_PRIMARY;
    } else if (probeAddress(ADDR_SECONDARY)) {
      i2c_addr_ = ADDR_SECONDARY;
    } else {
      Serial.println(F("[BMI160] Not found on 0x68 or 0x69! Check SDA=6, SCL=7, 3.3V, CSB."));
      fault_ = true;
      return false;
    }

    // 2. Soft Reset (wait 50ms for internal NVM reload)
    if (!writeReg(REG_CMD, CMD_SOFT_RESET)) {
      fault_ = true;
      return false;
    }
    delay(50);

    // Re-verify Chip ID after reset
    uint8_t chip_id = 0;
    if (!readReg(REG_CHIP_ID, chip_id) || chip_id != CHIP_ID_VAL) {
      Serial.printf("[BMI160] Chip ID mismatch after reset: 0x%02X\n", chip_id);
      fault_ = true;
      return false;
    }

    // 3. Switch Gyroscope to Normal Mode (Datasheet min startup time: 80ms -> use 100ms)
    if (!writeReg(REG_CMD, CMD_GYR_NORMAL)) {
      fault_ = true;
      return false;
    }
    delay(100);

    // 4. Verify PMU_STATUS confirms Gyro Normal Mode (bits [3:2] == 0b01)
    uint8_t pmu = 0;
    bool gyr_normal_ok = false;
    for (int attempt = 0; attempt < 3; attempt++) {
      if (readReg(REG_PMU_STATUS, pmu) && ((pmu & 0x0C) == 0x04)) {
        gyr_normal_ok = true;
        break;
      }
      delay(20);
    }
    if (!gyr_normal_ok) {
      Serial.printf("[BMI160] Gyro failed to enter Normal Mode (PMU=0x%02X)\n", pmu);
      fault_ = true;
      return false;
    }

    // 5. Configure Gyro ODR=800Hz + OSR4 HW LPF (63.65Hz cutoff) & Range ±500 dps
    if (!writeReg(REG_GYR_CONF, CONF_800HZ_OSR4)) {
      fault_ = true;
      return false;
    }
    delay(2);

    if (!writeReg(REG_GYR_RANGE, RANGE_500DPS)) {
      fault_ = true;
      return false;
    }
    delay(2);

    // 6. Verify ERR_REG has no configuration error (bits [4:0] == 0)
    uint8_t err = 0;
    if (!readReg(REG_ERR_REG, err) || (err & 0x1F) != 0) {
      Serial.printf("[BMI160] ERR_REG reported fault: 0x%02X\n", err);
      fault_ = true;
      return false;
    }

    present_ = true;
    fault_ = false;
    Serial.printf("[BMI160] Connected @ 0x%02X (ID=0x%02X, 800Hz OSR4, +/-500dps)\n",
                  i2c_addr_, chip_id);
    return true;
  }

  // Ultra-fast 2-byte Little-Endian Z-axis read (~110 µs @ 400kHz I2C)
  bool readGyroZRaw(int16_t& out_z) {
    if (!present_ || i2c_addr_ == 0) {
      fault_ = true;
      return false;
    }

    Wire.beginTransmission(i2c_addr_);
    Wire.write(REG_GYR_Z_LSB);
    if (Wire.endTransmission(false) != 0) {
      recordError();
      return false;
    }

    uint8_t n = Wire.requestFrom(i2c_addr_, (uint8_t)2, (uint8_t)true);
    if (n != 2 || Wire.available() < 2) {
      while (Wire.available()) (void)Wire.read();
      recordError();
      return false;
    }

    uint8_t lsb = Wire.read();
    uint8_t msb = Wire.read();
    out_z = (int16_t)(((uint16_t)msb << 8) | (uint16_t)lsb);

    consecutive_errors_ = 0;
    fault_ = false;
    return true;
  }

  bool isPresent() const { return present_; }
  bool isFault() const { return fault_; }
  uint8_t address() const { return i2c_addr_; }
  uint32_t totalErrors() const { return total_errors_; }

private:
  bool probeAddress(uint8_t addr) {
    Wire.beginTransmission(addr);
    Wire.write(REG_CHIP_ID);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)1, (uint8_t)true) != 1) return false;
    uint8_t id = Wire.read();
    return (id == CHIP_ID_VAL);
  }

  bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(i2c_addr_);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission(true) == 0);
  }

  bool readReg(uint8_t reg, uint8_t& out) {
    Wire.beginTransmission(i2c_addr_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(i2c_addr_, (uint8_t)1, (uint8_t)true) != 1) return false;
    out = Wire.read();
    return true;
  }

  void recordError() {
    total_errors_++;
    if (consecutive_errors_ < 255) consecutive_errors_++;
    if (consecutive_errors_ >= 3) {
      fault_ = true;
    }
  }

  uint8_t  i2c_addr_           = 0;
  bool     present_            = false;
  bool     fault_              = false;
  uint8_t  consecutive_errors_ = 0;
  uint32_t total_errors_       = 0;
};
