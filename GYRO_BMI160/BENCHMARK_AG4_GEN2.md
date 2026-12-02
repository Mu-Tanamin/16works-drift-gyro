# Benchmark Analysis: ARK EDGE AG-4 Gen 2 Gyro vs 16WORKs BMI160 Plan

อ้างอิง: [ARK EDGE RC DRIFT AG-4 Gen 2 Gyro](https://www.arkedgerc.com/products/ark-edge-rc-drift-ag-4-gen-2-gyro)

---

## 1. โครงสร้างการจูนของ ARK EDGE AG-4 Gen 2

AG-4 Gen 2 เป็นไจโรเฉพาะทางสำหรับรถ Micro RC Drift 1/24–1/28 (RWD/AWD) ที่มี Bluetooth App ในตัว จุดเด่นคือ **ไม่ให้ผู้ใช้ไปหมุนค่า PID/Slew ดิบแยกทีละตัว** แต่จัดกลุ่มเป็น:

### A. 5 Preset Driving Profiles (Mode 1–5)
เปลี่ยนคาแร็กเตอร์ Curve + ความไวการตอบสนองทั้งชุดให้สัมพันธ์กันอัตโนมัติ:
1. **Mode 1 (Novice / Safe)**: เสถียรสูงสุด กันสปิน เหมาะกับมือใหม่หรือพื้นลื่นมาก
2. **Mode 2 (Smooth Drift)**: เปลี่ยนถ่ายน้ำหนักนุ่มนวล ไหลลื่น เหมาะกับสนามโค้งกว้าง/สเกล
3. **Mode 3 (Standard / All-Around)**: ค่ากลางสมดุล เหมาะกับสนามทั่วไป
4. **Mode 4 (Aggressive / Track)**: จับอาการเร็ว สลับไลน์ (Transition) คม เหมาะกับสนามแคบ/เกาะ
5. **Mode 5 (Competition / Expert)**: ตอบสนองดิบและตรงมือคนขับมากที่สุด ลดการแทรกแซงของไจโร

### B. พารามิเตอร์จูนหลัก (มีแค่ 4 แกนหลัก)
1. **Sensitivity / Gain** *(ผ่าน CH3 บนรีโมทหรือในแอป)* — ความแรงโดยรวมของไจโร
2. **Gyro Mode (1–5)** — เลือก Response Curve ทั้งชุด (แทนที่จะแยก P / D / S-Curve / Snap / Return)
3. **Gyro Damping** — ตัดอาการล้อสั่น (High-Gain Oscillation / Shudder) โดยไม่ทำให้ความเร็วแก้อาการตก
4. **Steering Ratio / Priority (PCA)** — สัดส่วนการให้น้ำหนักมือคนขับเทียบกับแรงแก้ไจโร

### C. ตั้งค่าเชิงกล (Setup)
- Center / Left EPA / Right EPA และทิศทาง Gyro (Normal/Reverse)

---

## 2. ความสัมพันธ์กับสิ่งที่เรากำลังแก้ในโปรเจกต์ `GYRO_BMI160`

| สิ่งที่ AG-4 Gen 2 ทำ | ปัญหาใน `GYRO.ino` (V3.4) เดิม | แนวทางนำมาใช้ใน `GYRO_BMI160` |
| :--- | :--- | :--- |
| **รวม Curve เป็น 5 Mode สำเร็จรูป** | แยก `P`, `D`, `S-Curve`, `Snap`, `Return` ออกมาให้ปรับอิสระ → ปรับพลาดตัวเดียวรถเพี้ยนทั้งคัน | ทำ **5 Profiles (Mode 1–5)** ที่จูนชุดค่า `Base P`, `D`, `Expo`, `Snap/Return` ให้สมดุลและไม่ตีกัน |
| **Damping แยกชัดและไม่หน่วงเฟส** | ค่า `Damper` เดิมกลับหัว (ยิ่งเพิ่มยิ่งสั่น) และไปขวาง D-Term ทำให้เกิด Phase Lag | ใช้ **BMI160 Hardware Filter (`gyr_bwp`)** + **Damping ที่ทิศทางตรงความเข้าใจ** (ยิ่งเพิ่ม = ยิ่งนิ่ง) โดยไม่ทำให้ล้อแก้ช้า |
| **Priority Control (PCA)** | มี `Steering Priority` อยู่แล้ว แต่ถูกกลบด้วยค่าอื่นที่ตีกัน | คงไว้เป็น 1 ใน 3 สไลเดอร์หลัก ให้ปรับน้ำหนักมือคนขับได้ชัดเจน |
| **Gain เดี่ยวผ่าน CH3** | `P-Gain` ในเว็บไปคูณซ้ำกับ `CH3` บนรีโมท | ให้ **CH3 เป็น Gain หลักตัวเดียว** (Base Gain ถูกคุมโดย Profile 1–5) |
| **Bluetooth App Tuning** | มี BLE 5.0 Web Bluetooth อยู่แล้ว (ข้อดีคือไม่ต้องลงแอป เปิดผ่านเว็บ/Bluefy ได้เลย) | ปรับ UI เว็บให้คลีนและเข้าใจง่ายแบบ AG-4 Gen 2: เลือก Mode 1–5 + ปรับแค่ `Damping` กับ `Steering Priority` |

---

## 3. ตัวอย่างตาราง Mapping ของ 5 Profiles สำหรับ `GYRO_BMI160` (Draft)

> ค่าด้านล่างเป็นโครงร่างเริ่มต้น (Base Tuning) ที่จะนำไปทดสอบจริงบนรถ 1/24–1/28 กับเซนเซอร์ BMI160 + เซอร์โว AFRC 333Hz

| Profile | คาแร็กเตอร์ | Internal P Scale | Predictive D | Expo Shaping | Snap / Return Ratio | Default Priority |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Mode 1: Safe** | กันสปิน นิ่งสุด | 1.15x | สูงเล็กน้อย (เบรกท้ายไว) | นุ่มตรงกลาง | เร็ว / คืนช้าลงเล็กน้อย | 20% |
| **Mode 2: Smooth** | ไหลลื่น สเกล | 1.00x | ปานกลาง-ต่ำ | นุ่มต่อเนื่อง | กลาง-เร็ว / คืนนุ่ม | 30% |
| **Mode 3: Standard** | สมดุล (Default) | 1.00x | ปานกลาง | สมดุล | เร็ว / คืนสมดุล | 35% |
| **Mode 4: Track** | คม สลับไลน์ไว | 0.95x | ปานกลาง-สูง | คมขึ้น | เร็วมาก / คืนไว | 45% |
| **Mode 5: Expert** | ดิบ ตรงมือที่สุด | 0.85x | ต่ำ (เป็นธรรมชาติ) | ใกล้ Linear | เต็มสปีดเซอร์โว | 60% |

*(หมายเหตุ: ผู้ใช้ยังสามารถปรับ `Damping` และ `Steering Priority` ละเอียดเพิ่มทับลงบนแต่ละ Profile ได้โดยไม่ทำให้ระบบเสียสมดุล)*
