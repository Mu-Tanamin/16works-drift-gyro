# 16WORKs Drift Gyro — BMI160 Edition (Preparation & Research)

โฟลเดอร์นี้ใช้สำหรับรวบรวมข้อมูล ออกแบบ และเตรียมพัฒนาเฟิร์มแวร์ RC Drift Gyro รุ่นใหม่บน **ESP32-C3 Super Mini** โดยอัปเกรดเซนเซอร์จาก **MPU6050** เป็น **Bosch BMI160**

---

## 1. เปรียบเทียบ MPU6050 vs BMI160 (สำหรับงาน Micro RC Drift)

| หัวข้อ | MPU6050 (เวอร์ชันเดิม V3.4) | Bosch BMI160 (เวอร์ชันใหม่) |
| :--- | :--- | :--- |
| **Interface** | I2C (400 kHz) | I2C (สูงสุด 1 MHz) หรือ SPI (สูงสุด 10 MHz) |
| **I2C Address** | `0x68` / `0x69` | `0x68` (SDO=GND) / `0x69` (SDO=VDDIO) |
| **Chip ID (`WHO_AM_I`)** | `0x68` (Reg `0x75`) | `0xD1` (Reg `0x00`) |
| **Gyro ODR (Sampling Rate)** | สูงสุด 1 kHz (เมื่อเปิด DLPF) | 25 Hz – **3200 Hz** (แนะนำ 400 / 800 / 1600 Hz) |
| **Gyro Range (Full Scale)** | ±250 / ±500 / ±1000 / ±2000 dps | ±125 / ±250 / ±500 / ±1000 / ±2000 dps |
| **Byte Order (Data Register)** | Big-Endian (MSB ก่อน) | **Little-Endian** (LSB ก่อน) |
| **Gyro Noise Density** | ~0.005–0.01 dps/√Hz | ~0.007 dps/√Hz (นิ่งกว่าและ Drift น้อยกว่า) |
| **Hardware Filter (LPF)** | DLPF (5–260 Hz) | `gyr_bwp` (OSR4 / OSR2 / Normal) |
| **การกินไฟ (Gyro Only/IMU)** | ~3.6 mA | ~0.925 mA (Gyro + Accel Normal Mode) |

---

## 2. แผนผังฮาร์ดแวร์เบื้องต้น (ESP32-C3 Super Mini)

คง Pinout หลักของระบบเดิมไว้ทั้งหมด (เปลี่ยนเฉพาะส่วนเชื่อมต่อเซนเซอร์):

| ขา ESP32-C3 | อุปกรณ์ | หมายเหตุ |
| :--- | :--- | :--- |
| **GPIO 2** | Receiver `CH1` | Steering Input (Interrupt CHANGE) |
| **GPIO 3** | Receiver `CH3` | Gyro Gain Input (1500 µs = 0%, Deadband ±10 µs) |
| **GPIO 4** | Servo Signal | AFRC D2114TG-S (333 Hz, 14-bit LEDC) |
| **GPIO 8** | Onboard LED | Status LED (Active LOW) |
| **GPIO 9** | Onboard BOOT | Zero Gyro / Offline Setup / PIN Reset |
| **GPIO 6 / 7** | BMI160 `SDA` / `SCL` | **I2C (400 kHz)** — ใช้สายและ Pinout เดิมแทน MPU6050 ได้เลย |

> **ข้อควรระวังเรื่องไฟเลี้ยง:** โมดูล BMI160 (GY-BMI160) บางรุ่นมี LDO 3.3V ในตัว บางรุ่นรับได้แค่ 3.3V เท่านั้น — ให้ตรวจสอบบอร์ดจริงก่อนต่อไฟ และต่อ `CSB` เข้า `3.3V` (หรือปล่อย pull-up ตามบอร์ด) เพื่อเลือกโหมด I2C

---

## 2.5 วิเคราะห์สาเหตุ: ทำไมเวอร์ชันเก่า (`GYRO.ino` V3.4) "ยิ่งปรับยิ่งพัง"?

จากการตรวจสอบโค้ดควบคุมใน [GYRO.ino](../GYRO.ino) พบ 5 สาเหตุหลักที่ทำให้พารามิเตอร์ 8 ตัวเดิมตีกันเอง:

1. **ค่า `Damper` กลับหัวกับความเข้าใจคนขับ**: ในโค้ดใช้สูตร EMA `raw * damper + prev * (1 - damper)` แปลว่า **ยิ่งปรับ Damper สูง = ยิ่งกรองน้อย (ยิ่งสั่น/ยิ่งไว)** ส่วนยิ่งปรับต่ำ = ยิ่งหน่วง (Phase Lag สูง) คนจูนที่เห็นล้อสั่นเลยเผลอเพิ่ม Damper ยิ่งสั่นหนักกว่าเดิม
2. **พารามิเตอร์ 8 ตัวผูกกันเป็นลูกโซ่ (Coupled Parameters)**: `P-Gain`, `D-Gain`, `S-Curve`, `Snap Speed`, `Return Speed`, `Damper`, `Deadband` และ `CH3 Gain` ต่างส่งผลต่อความเร็วและเฟสของเซอร์โวพร้อมกัน พอปรับตัวหนึ่งเพี้ยน (เช่น `Return Speed` ต่ำเกินไป หรือ `Damper` หน่วงเกินไป) จะเกิด Phase Lag ทำให้รถแกว่ง (Wobble/Tank-slapper) แล้วพอไปแก้ตัวอื่นต่อก็ยิ่งหลุดจุดสมดุล
3. **`S-Curve` เดิมไปลดแรงจับในช่วงดริฟท์ปกติ**: สูตร Expo เดิมหารด้วย `350 °/s` ทำให้ช่วงความเร็วหมุนปกติของรถ 1/24–1/28 (`30–180 °/s`) แรงจับไจโรตกลงฮวบ พอคนขับเพิ่ม `S-Curve` รถเลยหมุนสปินง่ายขึ้น ต้องไปเร่ง `P-Gain` ชดเชยจนช่วงสะบัดแรงโอเวอร์ชูต
4. **`P-Gain` ซ้ำซ้อนกับ `CH3` บนรีโมท**: ทั้งสองตัวคูณค่าเดียวกัน ทำให้ช่วงใช้งานจริงของ CH3 เพี้ยนง่าย (เช่น 20% ก็สั่นแล้ว หรือ 100% ก็ยังจับไม่อยู่)
5. **`D-Gain` + `Deadband` มีรอยต่อและ Phase Lag**: ค่า D คำนวณจากสัญญาณที่ผ่าน Damper แล้วและมี EMA ซ้อนอีกชั้น + Deadband แบบตัดที่ `120 °/s²` พอเร่ง D สูงจึงเกิดอาการกระตุกหรือดีดผิดจังหวะ

---

## 2.6 แนวทางออกแบบระบบจูนใหม่ (Simplified & Foolproof Tuning)

ยังคงฟิสิกส์การควบคุมดริฟท์ไว้ครบข้างใน (Pure Normal Rate P+D, Asymmetric Slew Rate, Steering Priority, S-Curve, Anti-Jitter) แต่ **ซ่อนค่าคณิตศาสตร์ที่ตีกันไว้ข้างใน** และเปิดให้ผู้ใช้ปรับเฉพาะสิ่งที่เข้าใจง่าย ปรับยังไงก็ไม่พัง:

### โหมดจูนหลัก (เหลือแค่ 3 สไลเดอร์ + 3 Preset)
* **CH3 บนรีโมท (0–100%)**: เป็นตัวคุม **Main Gain** ตัวเดียวจบ (ล็อก Base Gain ภายในให้จุดหวานอยู่ที่ CH3 ~50–70%)
* **1. Response / Curve (1–6 หรือ 0–100%)** — *ความคมในการจับอาการ*
  * ต่ำ = นุ่มนวล ไหลลื่น / สูง = จับไว คม เด้งสวนเร็ว
  * *(ระบบภายในปรับสมดุล S-Curve + Predictive D + Snap Speed ให้สัมพันธ์กันอัตโนมัติ)*
* **2. Damper / Anti-Wobble (0–100%)** — *ลดอาการล้อสั่นและท้ายดีด*
  * **ทิศทางตรงความเข้าใจ**: ยิ่งเพิ่ม = ยิ่งนิ่งและนุ่มขึ้น (คุม Filter + Return Ratio ให้อยู่ในช่วงปลอดภัย ไม่มี Phase Lag จนแกว่ง)
* **3. Steering Priority (0–100%)** — *น้ำหนักมือคนขับตอนสลับไลน์*
  * ต่ำ = ไจโรช่วยประคองแน่น / สูง = มือคนขับเป็นใหญ่ สลับไลน์ (Transition) คล่องขึ้น
* **Presets (คลิกเดียวเปลี่ยนฟีล)**: `SMOOTH` · `BALANCED` · `COMPETITION`

### โหมดตั้งค่าเชิงกล (ตั้งครั้งเดียวตอนประกอบรถ)
* `Servo Sub-Trim` (Live), `EPA Left / Right`, `Gyro Direction`, `Servo Freq (333Hz/50Hz)`, `Zero Gyro`

---

## 3. ข้อมูล Register สำคัญของ BMI160 (อ้างอิงเบื้องต้น)

* **`0x00` (`CHIP_ID`)**: อ่านแล้วต้องได้ `0xD1`
* **`0x7E` (`CMD`)**:
  * `0xB6` = Soft Reset (รอ ~15–50 ms หลังรีเซ็ต)
  * `0x15` = ตั้ง Gyro เป็น **Normal Mode** (รอ ~80 ms ให้ Gyro พร้อมทำงาน)
  * *(ไม่จำเป็นต้องเปิด Accelerometer หากใช้เฉพาะแกน Z Gyro — ช่วยประหยัดไฟและลดความร้อน)*
* **`0x42` (`GYR_CONF`)**:
  * Bits `[3:0]` (`gyr_odr`): `0x0A` = 400 Hz, `0x0B` = 800 Hz, `0x0C` = 1600 Hz, `0x0D` = 3200 Hz
  * Bits `[5:4]` (`gyr_bwp`): `0x00` = OSR4 (กรองนุ่มสุด), `0x01` = OSR2, `0x02` = Normal
* **`0x43` (`GYR_RANGE`)**:
  * `0x00` = ±2000 dps (`16.4 LSB/(°/s)`)
  * `0x01` = ±1000 dps (`32.8 LSB/(°/s)`)
  * `0x02` = ±500 dps (`65.6 LSB/(°/s)`)
  * `0x03` = ±250 dps (`131.2 LSB/(°/s)`)
* **`0x0C`–`0x11` (`DATA_8` ถึง `DATA_13`)**:
  * `0x0C` = `GYR_X_LSB`, `0x0D` = `GYR_X_MSB`
  * `0x0E` = `GYR_Y_LSB`, `0x0F` = `GYR_Y_MSB`
  * **`0x10` = `GYR_Z_LSB`, `0x11` = `GYR_Z_MSB`** *(อ่านแค่ 2 bytes นี้ได้เลย ลดเวลาบนบัส!)*
* **`0x03` (`PMU_STATUS`)**: ตรวจสอบว่าบิต `[3:2]` (`gyr_pmu_status`) = `01` (Normal Mode)

---

## 4. สิ่งที่ต้องคงไว้จากระบบเดิม (`GYRO.ino`)

- [ ] **Pure Normal Rate Mode (P + D) เท่านั้น** (ไม่มี AVCS / Heading Hold / I-Gain)
- [ ] **CH3 Gain Mapping**: Center ล็อกที่ `1500 µs` ±10 µs = 0%, เพิ่ม 0–100% เท่ากันทั้งสองฝั่ง
- [ ] **Micro Drift Dynamics**: Asymmetric Slew Rate (Snap / Return), Predictive D-Term, Steering Priority, S-Curve Expo, Damper Filter, Deadband
- [ ] **Servo Output**: AFRC D2114TG-S @ 333 Hz, Native Center `1520 µs` + `servo_trim`
- [ ] **BLE 5.0 Web Bluetooth Tuner**: ใช้ร่วมกับ `index.html` (CPU 80 MHz, BLE +3 dBm)
- [ ] **I2C/Sensor Fault Pass-Through**: หากเซนเซอร์หลุด/ค้าง ให้ส่ง CH1 ตรงไปเซอร์โวทันที

---

## 5. ไฟล์ทั้งหมดในโฟลเดอร์ `GYRO_BMI160/`

| ไฟล์ | หน้าที่ |
| :--- | :--- |
| [GYRO_BMI160.ino](./GYRO_BMI160.ino) | Main Sketch (`setup()`, Deterministic 400 Hz `loop()`, Calibration, ปุ่ม BOOT) |
| [config.h](./config.h) | Pinout, `GyroConfig` (8 ค่า), ตาราง 5 Driving Profiles, NVS `"gyro_bmi"` |
| [bmi160_i2c.h](./bmi160_i2c.h) | Direct I2C Driver (Auto `0x68`/`0x69`, Chip ID `0xD1`, 800 Hz OSR4, 2-Byte Z Read) |
| [rc_input.h](./rc_input.h) | Integer-Only ISR (`CH1`/`CH3`) + Critical-Section Snapshot + CH3 Gain (ล็อก 1500 µs) |
| [drift_control.h](./drift_control.h) | Pure Normal Rate (P+D) Control Engine (แยก P/D Path, Intuitive Damping, Asymmetric Slew) |
| [servo_out.h](./servo_out.h) | ESP32 Core 3.x LEDC PWM (333 Hz AFRC D2114TG-S / 50 Hz, 14-bit, Center 1520 µs) |
| [ble_tuner.h](./ble_tuner.h) | BLE 5.0 (+3 dBm, `16WORKs-BMI-XXXX`, UUID `16b00001-...`), Thread-Safe Mailbox, PIN & Driving Guard |
| [index.html](./index.html) | Web Bluetooth Tuner สไตล์ AG-4 Gen 2 (หน้าหลัก 4 ค่า + ปุ่มแยกหน้า `EPA & Chassis Setup`) |
| [BENCHMARK_AG4_GEN2.md](./BENCHMARK_AG4_GEN2.md) | วิเคราะห์เปรียบเทียบ ARK EDGE AG-4 Gen 2 |
| [ARCHITECTURE_PLAN.md](./ARCHITECTURE_PLAN.md) | แผนโครงสร้างโปรแกรมและการป้องกันการตีกันเอง 4 ชั้น |

---

## 6. วิธีอัปโหลดผ่าน Arduino IDE (ESP32 Arduino Core 3.x)

1. เปิดไฟล์ `GYRO_BMI160/GYRO_BMI160.ino` ใน Arduino IDE (ทุกไฟล์ `.h` ในโฟลเดอร์จะเปิดเป็น Tab อัตโนมัติ และ **ไม่ต้องติดตั้ง Library BMI160 เพิ่ม**)
2. ตั้งค่าบอร์ดในเมนู **Tools**:
   - **Board**: `ESP32C3 Dev Module`
   - **Partition Scheme**: `Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)`
   - **USB CDC On Boot**: `Enabled`
3. กด Upload → วางรถให้นิ่ง ~1 วินาทีตอนเปิดสวิตช์ (รอไฟ LED ดับ = พร้อมขับ)
4. เปิด `GYRO_BMI160/index.html` ผ่าน HTTPS (หรือ `localhost` บน Chrome / Bluefy บน iOS) แล้วกด **`CONNECT BLE`** เลือก **`16WORKs-BMI-XXXX`** (PIN เริ่มต้น `1616`)
