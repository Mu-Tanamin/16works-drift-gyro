# แผนโครงสร้างโปรแกรม & การป้องกันโปรแกรมตีกันเอง (`GYRO_BMI160`)

เอกสารนี้วางสถาปัตยกรรมซอฟต์แวร์สำหรับ **16WORKs Drift Gyro — BMI160 Edition** บน **ESP32-C3 Super Mini (Single-Core RISC-V @ 80 MHz)** โดยมีเป้าหมาย 2 อย่างควบคู่กัน:
1. **จูนง่าย ไม่พัง** (สไตล์ ARK EDGE AG-4 Gen 2: 5 Profiles + Damping + Steering Priority + CH3 Gain)
2. **ป้องกันการ "ตีกันเอง" ครบทั้ง 4 ชั้น** (อัลกอริทึมควบคุม / งาน Real-time ใน MCU / เวอร์ชันเก่า-ใหม่ / โครงสร้างโค้ด)

---

## 1. แผนผังไฟล์แบบ Modular (แยกความรับผิดชอบชัดเจน)

เก็บไฟล์ทั้งหมดไว้ในโฟลเดอร์ `GYRO_BMI160/` แบบ **Self-Contained** (Arduino IDE จะเปิดทุกไฟล์เป็น Tab อัตโนมัติ และไม่ไปยุ่งกับ `GYRO.ino` ตัวเก่าที่ Root):

```text
GYRO_BMI160/
├── GYRO_BMI160.ino       # Main Orchestrator: setup(), Deterministic 400Hz loop(), State Machine, BOOT Button
├── config.h              # Pinout, GyroConfig, ตาราง 5 Profiles, NVS ("gyro_bmi"), Atomic Staging
├── bmi160_i2c.h          # Direct I2C Driver สำหรับ BMI160 (Auto 0x68/0x69, ID 0xD1, 2-Byte Z Read, Fault Guard)
├── rc_input.h            # Integer-Only ISR (CH1/CH3) + Critical Section Snapshot + Anti-Jitter Filter + CH3 Gain
├── drift_control.h       # Pure Normal Rate (P+D) Control Engine (Isolated State struct, Unit-Testable)
├── servo_out.h           # ESP32 Core 3.x LEDC 333Hz/50Hz (14-bit), Native 1520µs + Sub-Trim + EPA
├── ble_tuner.h           # BLE 5.0 (+3 dBm, "16WORKs-BMI-XXXX"), PIN Guard, Driving Guard, Staged Mailbox
├── index.html            # Web Bluetooth UI โฉมใหม่ (5 Mode Cards + 2 Sliders + Setup Panel)
├── README.md             # ภาพรวมและข้อมูลเซนเซอร์ BMI160
├── BENCHMARK_AG4_GEN2.md # วิเคราะห์เปรียบเทียบ ARK EDGE AG-4 Gen 2
└── ARCHITECTURE_PLAN.md  # เอกสารแผนการเขียนโปรแกรมฉบับนี้
```

> **กฎการไหลของข้อมูล (One-Way Data Flow):**
> โมดูลย่อยห้ามแก้ค่าตัวแปรของโมดูลอื่นโดยตรง — ทุกอย่างไหลทางเดียวใน `loop()` เท่านั้น:
> `rc_input (snapshot)` + `bmi160_i2c (gyro_z)` → `drift_control.step()` → `servo_out.write()`

---

## 2. การป้องกันโปรแกรม "ตีกันเอง" ทั้ง 4 ชั้น (Anti-Conflict Architecture)

### ชั้นที่ 1: ป้องกันอัลกอริทึมควบคุมตีกันเอง (Control Loop Isolation)

แก้จุดอ่อนทั้งหมดของ V3.4 ด้วยการแยกสายสัญญาณและบังคับขอบเขตความปลอดภัย (Invariants):

```text
BMI160 (800Hz ODR + OSR4 HW Filter, Cutoff 63.65Hz)
   │
   ▼  raw_gyro_z (deg/s) -> Smooth Continuous Deadband (0.4 deg/s, ล็อกตายตัว)
   │
   ├──► [P-Path] ──► Intuitive Damping LPF (cutoff 55Hz → 18Hz ตาม Damping 0–100%)
   │                    └──► Gentle Progressive Curve (ตาม Profile 1–5, ไม่ทำแรงกลางหาย)
   │                    └──► × profile.base_p
   │
   └──► [D-Path] ──► แยกคำนวณจากสัญญาณก่อน Damping LPF (ป้องกัน Phase Lag ซ้อน!)
                        └──► Band-Limited Derivative (1st-order LPF บนตัว D เอง ~20Hz)
                        └──► Soft Clamp (จำกัดแรงกระชากสูงสุดไม่ให้ดีดเต็มลิมิต)
                        └──► × profile.base_d
   │
   ▼  (p_term + d_term) × active_gain   [active_gain = ch3_gain × (1 - driver_ratio × priority)]
   │
   ▼  Asymmetric Slew Limiter (ทำงานเฉพาะ gyro_corr, ไม่ยุ่งกับมือคนขับ!)
      - snap_speed   : ตาม Profile (สูงเสมอเพื่อให้ AFRC 333Hz ดักสไลด์ทัน)
      - return_speed : บังคับสัดส่วนปลอดภัย (>= 55% ของ snap และปรับตาม Damping อย่างนุ่มนวล)
   │
   ▼  final_us = (1520 + servo_trim) + steering_input - gyro_corr  ──► Clamp [EPA_L, EPA_R]
```

**สิ่งที่รับประกันว่าปรับยังไงก็ไม่พัง:**
1. **`Damping (0–100%)` ทิศทางตรงความเข้าใจจริง**:
   - `0%` = กรองน้อยสุด (Cutoff ~55 Hz), คมไวสุด
   - `100%` = กรองนุ่มสุด (Cutoff ~18 Hz) + เพิ่ม Micro-Hysteresis เล็กน้อยเพื่อตัดอาการล้อสั่นที่ Gain สูง
   - *ไม่ทำให้เกิด Phase Lag จนรถแกว่ง* เพราะขอบเขตต่ำสุดถูกล็อกไว้ที่ 18 Hz และไม่ไปขวางเส้นทาง `D-Path`
2. **ไม่มี `P-Gain` มาตีกับ `CH3`**:
   - Base Gain ถูกคาลิเบรตไว้ใน 5 Profiles ให้จุดหวานอยู่ที่ `CH3 = 45%–75%` เสมอ
3. **Curve รูปแบบใหม่ (Monotonic & Full Mid-Range)**:
   - เลิกใช้สูตร `x²/350` ที่ทำให้แรงจับช่วง 30–180 °/s หายไป เปลี่ยนเป็น Gentle Blending Curve ที่ยังคงแรงจับช่วงดริฟท์ปกติไว้เต็มที่ แต่เกลี่ยความนุ่มรอบศูนย์กลางตาม Profile
4. **D-Term ปลอดภัย (No Spike / No Sudden Step)**:
   - ใช้ Band-Limited Derivative แบบต่อเนื่อง + Soft Clamp (ไม่ใช้ Hard Threshold 120 °/s² ที่กระตุกเปิด-ปิด)

---

### ชั้นที่ 2: ป้องกันงาน Real-Time ใน ESP32-C3 ตีกันเอง (ISR / BLE / I2C / Flash)

ESP32-C3 มีแค่ **1 Core (RISC-V ไม่มี Hardware FPU)** ที่รันทั้ง Control Loop, RC Interrupts และ BLE Stack พร้อมกัน จึงต้องวางกติกาดังนี้:

| ความเสี่ยงที่อาจตีกัน | ปัญหาในโค้ดแบบเดิม | วิธีป้องกันใน `GYRO_BMI160` |
| :--- | :--- | :--- |
| **1. ISR vs Control Loop** | ตัวเก่าคำนวณ `float` EMA ใน `IRAM_ATTR` ISR (RISC-V ไม่มี FPU → ISR ช้าและเสี่ยง Torn Read) | **ISR เป็น Integer 100% (< 2 µs)**: แค่จับ `micros()`, เช็คช่วง `850..2150`, เก็บลง `raw_us` + `last_rx_us` ส่วน Median-3 / EMA / Deadband ย้ายมาทำใน `loop()` ผ่าน `portMUX_TYPE` Critical Section |
| **2. BLE Callback vs `runDriftMode()`** | BLE `onWrite()` รันคนละ FreeRTOS Task และแก้ `cfg` กลางคันขณะที่ลูปควบคุมกำลังอ่าน | **Double-Buffered Config Mailbox**: `onWrite()` แค่ parse + validate ลง `staged_cfg` พร้อม `portENTER_CRITICAL` แล้วตั้งแฟล็ก `cfg_pending = true` → `loop()` จะ copy `staged_cfg` เข้า `active_cfg` **เฉพาะช่วงต้นรอบ** ก่อนคำนวณ |
| **3. Flash (NVS) Write vs Servo PWM** | การเขียน Flash บน ESP32 จะหยุด Cache ชั่วคราวหลาย ms ทำให้เซอร์โวสะดุดหรือพลาดขอบพัลส์ RC | **Idle-Only Debounced Save**: อนุญาตให้เขียน NVS เฉพาะตอนรถนิ่งสนิท (`Driving Guard`) + หน่วง debounce `>= 500 ms` + แยก cache กันเขียนซ้ำ และรีเซ็ต `last_control_time = micros()` + `prev_gyro_z` ทันทีหลังเขียนเสร็จ |
| **4. I2C Bus Hang vs Control Loop** | สายหลวม/ไฟตกทำให้ I2C ค้าง ส่งผลให้บังคับเลี้ยวไม่ได้ | **Direct Wire + 2ms Timeout + Pass-Through**: อ่านแค่ 2 ไบต์ (`0x10..0x11`, ~110 µs @ 400kHz), ตั้ง `Wire.setTimeOut(2)`, หากพลาดต่อเนื่อง >= 3 ครั้งตัดเป็น Pass-through (CH1 ตรงไปเซอร์โว) ทันทีโดยไม่บล็อกลูป |
| **5. BLE Notify vs Timing Jitter** | ส่ง BLE บ่อยเกินหรือส่งก่อน `writeServo()` ทำให้จังหวะสั่งเซอร์โวแกว่ง | **Deterministic 400 Hz Loop (`2500 µs`)**: รัน `readRC → readBMI160 → control → writeServo` ให้จบก่อนเสมอ แล้วค่อยส่ง BLE Telemetry หลัง `writeServo()` ที่ความถี่ ~8 Hz (ทุก 125 ms) |
| **6. Thermal & Power Budget** | CPU 160MHz + BLE แรงเกินทำให้บอร์ดร้อนและ Drift | คง `setCpuFrequencyMhz(80)` + `ESP_PWR_LVL_P3 (+3 dBm)` และเปิดเฉพาะ **Gyroscope Normal Mode (`0x15`)** บน BMI160 (ปิด Accelerometer ไว้ → กินไฟน้อยกว่า 1 mA และลดความร้อนชิป) |

---

### ชั้นที่ 3: ป้องกันเวอร์ชันเก่า (MPU6050) ตีกับเวอร์ชันใหม่ (BMI160)

หากแฟลชบอร์ดเดิมหรือเปิดเว็บจูนใกล้รถหลายคันในสนาม:

| รายการ | เวอร์ชันเก่า (`GYRO.ino` V3.4) | เวอร์ชันใหม่ (`GYRO_BMI160`) | เหตุผลที่ต้องแยก |
| :--- | :--- | :--- | :--- |
| **NVS Namespace** | `"gyro_pro"` | **`"gyro_bmi"`** | ป้องกันค่าเก่าใน Flash มาทับหรือทำ Schema เพี้ยนเมื่อแฟลชทับบอร์ดเดิม |
| **BLE Device Name** | `16WORKs-GYRO-XXXX` | **`16WORKs-BMI-XXXX`** | แยกชื่อรถบนหน้าจอมือถือได้ทันที ไม่สับสนในสนาม |
| **BLE Service UUID** | `16a00001-...` | **`16b00001-...`** | เว็บใหม่จะเห็นและเชื่อมเฉพาะบอร์ด BMI160 (ไม่ส่ง JSON คนละชุดข้ามรุ่นกัน) |
| **Config Schema** | 13 fields (8 tuning + 5 mech) | **8 fields (3 tuning + 5 mech)** | ลดขนาด JSON packet เหลือ < 160 bytes ส่งผ่าน BLE เร็วและไม่แตกเฟรม |

---

### ชั้นที่ 4: ข้อควรระวังเฉพาะของ Bosch BMI160 (กันบักฮาร์ดแวร์)

1. **Auto-Detect Address (`0x68` / `0x69`)**: สแกนทั้งสอง Address ตอน `setup()` แล้วเช็ค `CHIP_ID (0x00) == 0xD1` — รองรับบอร์ด GY-BMI160 ทุกค่ายไม่ต้องแก้โค้ด
2. **Startup Timing Sequence ตาม Datasheet**:
   - ส่ง Soft Reset `CMD (0x7E) = 0xB6` → รอ `50 ms`
   - ส่ง Gyro Normal Mode `CMD (0x7E) = 0x15` → รอ `100 ms` *(Datasheet ขั้นต่ำ 80 ms)*
   - เช็ค `PMU_STATUS (0x03)`: `(val & 0x0C) == 0x04` เพื่อยืนยันว่า Gyro เข้า Normal Mode จริง
   - ตั้ง `GYR_CONF (0x42) = 0x0B` (**800 Hz ODR + OSR4**, -3 dB Cutoff = **63.65 Hz**) → รอ `2 ms`
   - ตั้ง `GYR_RANGE (0x43) = 0x02` (**±500 dps**, Sensitivity = **65.6 LSB/(°/s)**) → รอ `2 ms`
   - เช็ค `ERR_REG (0x02) == 0x00` เพื่อยืนยันว่าไม่มี Configuration Error
3. **Little-Endian Byte Order**:
   - อ่าน `0x10` (`GYR_Z_LSB`) และ `0x11` (`GYR_Z_MSB`) แล้วประกอบเป็น `int16_t raw_z = (int16_t)(((uint16_t)buf[1] << 8) | buf[0])` *(สลับฝั่งกับ MPU6050 ที่เป็น Big-Endian!)*
4. **Stillness Calibration**:
   - เก็บตัวอย่าง 300 จุดที่ 400 Hz (~0.75–1.2 วินาที) เช็ค `max - min <= STILLNESS_MAX_SPAN` (เช่น 180 LSB ≈ 2.7 °/s) พร้อมไฟ LED กะพริบระหว่างคาลิเบรต

---

## 3. โครงสร้างข้อมูล Config ใหม่ (`GyroConfig`)

ลดจาก 13 ตัวแปร เหลือ **8 ตัวแปรที่ชัดเจนและไม่ทับซ้อนกัน**:

```cpp
struct GyroConfig {
  // --- User Tuning (3 ตัวหลัก — เข้าใจง่าย ปรับไม่พัง) ---
  uint8_t profile;          // 1..5 (1=Safe, 2=Smooth, 3=Standard, 4=Track, 5=Expert)
  uint8_t damping;          // 0..100 % (ยิ่งมาก = ยิ่งนิ่ง/ลดล้อสั่น, ค่าเริ่ม 35%)
  uint8_t st_priority;      // 0..100 % (น้ำหนักมือคนขับ, ค่าเริ่มตาม Profile หรือ 35%)

  // --- Mechanical Setup (5 ตัว — ตั้งครั้งเดียวตอนประกอบรถ) ---
  int16_t limit_left;       // 800..2200 µs (Default 1100)
  int16_t limit_right;      // 800..2200 µs (Default 1900)
  int16_t servo_trim;       // -150..+150 µs (Default 0, Direct Steering Sub-Trim)
  uint16_t servo_freq;      // 333 Hz (AFRC D2114TG-S) หรือ 50 Hz
  bool    is_reversed;      // กลับทิศทางไจโร
};
```

> **พฤติกรรมเมื่อกดเลือก Profile (1–5) บนหน้าเว็บ:**
> เลือก Profile จะเปลี่ยนคาแร็กเตอร์ Curve + Base P + Predictive D + Snap/Return ทั้งชุดทันที โดยสามารถเลือกว่าจะคง `Damping` / `Steering Priority` ที่ผู้ใช้ปรับไว้ หรือกดปุ่ม Preset เพื่อให้โหลดค่าแนะนำของ Profile นั้นๆ ได้

---

## 4. แผนขั้นตอนการพัฒนาและทดสอบ (Implementation Phases)

| Phase | เป้าหมาย | วิธีตรวจสอบ (Verification) |
| :--- | :--- | :--- |
| **Phase 1: Core & Sensor Driver** | เขียน `config.h`, `bmi160_i2c.h`, `rc_input.h`, `servo_out.h` | แฟลชทดสอบ Serial Monitor: เจอ Chip ID `0xD1`, อ่านแกน Z นิ่ง (< ±0.3 °/s ตอนจอด), CH1/CH3 ไม่มี jitter, เซอร์โว 333Hz นิ่งสนิท |
| **Phase 2: Control Engine (5 Modes)** | เขียน `drift_control.h` + `GYRO_BMI160.ino` พร้อม `#ifdef SELFTEST` | รัน Self-Test จำลองอินพุตใน Serial (เช็ค NaN, ทิศทาง, Damping monotonic, Priority, Slew ไม่หน่วง CH1, Failsafe Pass-Through) |
| **Phase 3: BLE 5.0 & Web UI** | เขียน `ble_tuner.h` + `GYRO_BMI160/index.html` | ทดสอบต่อผ่าน Chrome/Bluefy, เปลี่ยน Mode 1–5, ปรับ Live Sub-Trim, เช็ค PIN Guard & Driving Guard, เช็ค NVS Persist หลังรีบูต |
| **Phase 4: Bench & Track Fine-Tuning** | ทดสอบบนรถจริง 1/24–1/28 (พื้นเรียบ/พื้นเกาะ) | ไล่เทียบความรู้สึก Mode 1→5 และเช็ค Damping 0%→100% ว่าไม่มีอาการล้อสั่นหรือท้ายดีดที่ CH3 50–80% |
