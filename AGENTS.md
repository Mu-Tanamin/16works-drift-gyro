# ESP32-C3 RC Drift Gyroscope - Workspace Guidelines & Rules

โปรเจกต์นี้คือระบบควบคุมไจโรสโคปช่วยดริฟท์สำหรับรถบังคับขนาดเล็ก (Micro RC Drift 1/24 - 1/28)

## 1. Hardware Pinout & Configuration Invariants
- **MCU Board**: ESP32-C3 Super Mini (RISC-V 160MHz, Flash 4MB)
- **Sensor**: MPU6050 เชื่อมต่อผ่าน I2C:
  - `SDA`: GPIO 6
  - `SCL`: GPIO 7
  - I2C Clock: 400kHz
- **RC Receiver Inputs**:
  - `CH1` (Steering Input): GPIO 2 (Interrupt CHANGE)
  - `CH3` (Gyro Gain): GPIO 3 (Interrupt CHANGE)
- **Actuator (Servo)**:
  - `Servo Signal`: GPIO 4
  - Servo Model: **AFRC D2114TG-S** (High-Speed Coreless Micro Digital Servo)
  - Servo Working Frequency: **333 Hz** (Period ~3003 µs, 14-bit resolution)
- **Onboard UI**:
  - `Status LED`: GPIO 8 (Active LOW, Built-in Blue LED)
  - `BOOT Button`: GPIO 9 (Active LOW, Built-in Switch with Internal Pullup)

## 2. Control System Constraints
- **Mode Policy**:
  - เวอร์ชันเก่า `GYRO.ino` (MPU6050 V3.4): ใช้ **Pure Normal Rate Mode (P + D) เท่านั้น**
  - เวอร์ชันใหม่ `GYRO_BMI160` (BMI160 V4.2+): รองรับ **2 โหมดผ่าน CH3** ตามสไตล์ DasMikro:
    - **CH3 ฝั่งลบ (`< 1490 µs`)**: **Normal Rate Mode (P + D ล้วน)**
    - **CH3 ฝั่งบวก (`> 1510 µs`)**: **Drift-Tuned AVCS (Leaky Heading Hold: P + Leaky-I + D)** พร้อม Steering Washout และ Anti-Windup
- **CH3 Gain Mapping**:
  - สัญญาณพัลส์ CH3 (1000 - 2000 µs) กึ่งกลาง 1500 µs (เลข 0 บนรีโมท) = 0% (ปิดไจโร)
  - หมุนไปฝั่งบวก (>1500 µs) หรือฝั่งลบ (<1500 µs) มี Center Deadband ±10 µs และเพิ่ม Gain 0% - 100% เท่ากันทั้งสองฝั่ง (`gain = min(1.0f, abs(ch3 - 1500) / 490.0f)` เมื่อ `abs(ch3 - 1500) > 10`)
- **Micro Drift Dynamics**:
  - ต้องคงระบบ **Asymmetric Slew Rate** (Snap Speed เด้งสวนเร็วเพื่อกันสปิน vs Return Speed คืนล้อนุ่มนวลเพื่อกันท้ายดีด)
  - ต้องคง **Predictive D-Term** (คำนวณความเร่งการหมุน), **Steering Priority** (ลดทอนไจโรตอนคนขับเลี้ยวสุด) และ **S-Curve Expo**
  - ต้องมี **Damper Filter** และ **Deadband** เพื่อตัด Noise ป้องกันเซอร์โวสั่นครางบนแชสซีรถเล็ก
  - **Direct Steering & Sub-Trim Rule**: รถ Direct Steering ให้ปรับชดเชยศูนย์ล้อหน้าด้วย **Servo Sub-Trim ในกล่องไจโร (`cfg.servo_trim`)** เท่านั้น เพื่อไม่ให้ Steering Priority บนรีโมทเพี้ยน
  - **Anti-Jitter & Vibration Filters**: ต้องมี RC Input EMA Filter + Steering Center Deadband (±3 µs) เพื่อป้องกันเซอร์โวกระตุกตอนจอดนิ่ง และเปิด MPU6050 Hardware DLPF (42Hz) + D-Term Low-Pass Filter เพื่อป้องกันเซอร์โวส่ายตอนกดคันเร่งเต็ม
  - **CH3 Invariant**: ค่ากลางของ CH3 ถูกล็อกตายตัวไว้ที่ **1500 µs** เสมอ (ห้าม Auto-Capture หรือเปลี่ยนแปลง) เพื่อให้เลข 0 บนรีโมทตรงกับ Gain 0% ตลอดเวลา
  - เซอร์โว AFRC D2114TG-S วาง Native Center ไว้ที่ **1520 µs** + `servo_trim`

## 3. Coding & Arduino IDE Standards for ESP32 Core 3.x
- **Core Requirement**: **ต้องใช้ ESP32 Arduino Core 3.x ขึ้นไป** (ใช้ `ledcAttach` / `ledcWrite` และ `BLECharacteristic::getValue()` ที่คืนค่าเป็น `String`)
- **Forward Declarations**: ต้องประกาศ Function Prototypes ไว้ที่ส่วนบนของไฟล์ `.ino` ทุกครั้งเพื่อป้องกันข้อผิดพลาด `'func' was not declared in this scope`
- **Arduino IDE Settings Reminder**:
  - Board: `ESP32C3 Dev Module`
  - Partition Scheme: `Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)` (ห้ามปล่อยว่าง เพื่อป้องกัน build.partitions.csv error)
  - USB CDC On Boot: `Enabled`
- **Thermal & Power Management**:
  - กำหนดความถี่ CPU เป็น **80 MHz** (`setCpuFrequencyMhz(80)`) เพื่อลดความร้อนบนบอร์ด Super Mini
  - ใช้ **BLE 5.0 Web Bluetooth** แทน Wi-Fi และตั้งกำลังส่งที่ **+3 dBm** (`BLEDevice::setPower(ESP_PWR_LVL_P3)`) เพื่อเสถียรภาพการเชื่อมต่อในสนามโดยยังคงความร้อนต่ำขณะขับขี่
