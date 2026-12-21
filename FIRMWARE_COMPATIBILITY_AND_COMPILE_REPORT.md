# Firmware Compatibility & Automated Compile-Validation Report

> **Penting:** Keberhasilan kompilasi (`PASS`) **bukan** merupakan keberhasilan pengujian perangkat fisik. Pengujian rangkaian, polaritas motor, kalibrasi PPR encoder, dan pembagi tegangan wajib dilakukan secara terpisah pada robot fisik (roda terangkat terlebih dahulu).

---

## 1. Lingkungan Toolchain & Library Terukur

| Komponen | Versi Terpasang |
|---|---|
| `arduino-cli` | `1.5.1` (Commit `01f3d4f2b`) |
| `arduino:avr` Core | `1.8.8` |
| `esp32:esp32` Core | `3.3.12` (Arduino-ESP32 3.x — menggunakan `ledcAttach()` & `ledcWrite()`) |
| `PubSubClient` | `2.8` (dibutuhkan untuk target ESP32 MQTT/TLS) |
| Built-in Libraries | `Wire`, `WiFi`, `WiFiClientSecure`, `ArduinoOTA`, `avr/pgmspace.h` |

---

## 2. Hasil Aktual Automated Compile-Validation (`npm run test:compile`)

Skrip [compile-validation.mjs](./tests/firmware/compile-validation.mjs) mengekspor kode langsung dari `generateMultiMcuFirmware()`, menyimpannya ke direktori sementara terisolasi (dengan kredensial dummy untuk MQTT/TLS), mengompilasinya dengan `arduino-cli`, lalu membersihkan seluruh file sementara.

| # | Target & Konfigurasi | FQBN | Status | Flash | Global RAM | Catatan |
|---|---|---|---|---|---|---|
| 1 | Arduino Uno (PWM/DIR + Ultrasonic + Encoder) | `arduino:avr:uno` | **PASS** | `11,028 B` (34%) | `560 B` (27%) | Tanpa `INPUT_PULLDOWN`, `COMM_TO_MS` valid |
| 2 | Arduino Uno (TB6612FNG + STBY + Encoder) | `arduino:avr:uno` | **PASS** | `11,058 B` (34%) | `560 B` (27%) | Pin `PIN_MOTOR_STBY` eksplisit (`LOW` saat boot/stop, `HIGH` saat `ARM`) |
| 3 | Arduino Nano New Bootloader (Dual-PWM + Encoder) | `arduino:avr:nano:cpu=atmega328` | **PASS** | `10,976 B` (35%) | `560 B` (27%) | 4 kanal PWM hardware (`D5`, `D6`, `D9`, `D10`) |
| 4 | Arduino Nano Old Bootloader (PWM/DIR + Ultrasonic + Encoder) | `arduino:avr:nano:cpu=atmega328old` | **PASS** | `11,028 B` (35%) | `560 B` (27%) | Kompatibel bootloader lama ATmega328P |
| 5 | ESP32 Dev Module (Serial + Motor + Encoder) | `esp32:esp32:esp32` | **PASS** | `309,955 B` (23%) | `24,296 B` (7%) | Arduino-ESP32 3.x `ledcAttach()` / `ledcWrite()` |
| 6 | ESP32 Dev Module (MQTT/TLS + Motor + Encoder) | `esp32:esp32:esp32` | **PASS** | `1,112,366 B` (84%) | `56,096 B` (17%) | Strict CA TLS verification (tanpa `setInsecure()`), dummy `astar_secrets.h` |
| 7 | ESP32-S3 (Serial + Motor + Encoder) | `esp32:esp32:esp32s3` | **PASS** | `340,905 B` (26%) | `24,376 B` (7%) | Arduino-ESP32 3.x `ledcAttach()` / `ledcWrite()` |
| 8 | ESP32-C3 (Serial + Motor + Encoder) | `esp32:esp32:esp32c3` | **SKIPPED** | — | — | Paket lokal `esp32c3-libs` tidak lengkap (`bootloader_qio_80m.elf` tidak ada di cache lokal `esp32:esp32 3.3.12`) |
| 9 | ESP32-C6 (Serial + Motor + Encoder) | `esp32:esp32:esp32c6` | **SKIPPED** | — | — | Paket lokal `esp32c6-libs` tidak lengkap (`bootloader_qio_80m.elf` tidak ada di cache lokal `esp32:esp32 3.3.12`) |

---

## 3. Komponen yang Didukung & Batasannya

### Motor Driver
- **`driver-generic-pwm-dir` (Generic 3-Pin H-Bridge: PWM + IN1 + IN2):** Interface generik untuk driver kelas L293D / L298N (2 PWM + 4 Digital Output). **Tidak mengontrol pin STBY.**
- **`driver-tb6612fng` (TB6612FNG Dual H-Bridge):** Mewajibkan pin `STBY` (`motorStby`, output digital). Firmware menahan `STBY = LOW` saat boot dan `safeStop()`, dan mengaktifkannya (`HIGH`) hanya saat `ARM`.
- **`driver-generic-in1-in2` (Generic 2-Pin Dual-PWM Bridge: IN1/IN2):** Interface generik untuk driver kelas MX1508 / DRV8833. Membutuhkan **4 pin PWM hardware** (2 per motor).

### Encoder & Odometri
- **`encoder-photoelectric-single`:** Menggunakan **single-channel `RISING` ISR** (`gTicksL++`, `gTicksR++`).
  - **BUKAN quadrature A/B:** Tidak mendeteksi arah putaran mundur secara independen dari sinyal motor.
  - **Kalibrasi PPR:** Nilai `PPR` harus diukur pada **poros roda (pasca-gearbox)**. Jika encoder terpasang pada poros motor sebelum gearbox, masukkan `PPR_efektif = PPR_motor × rasio_gearbox`.
  - Rumus konversi jarak per pulsa: `CM_PER_TICK = (2 × π × WHEEL_R_CM) / PPR`.
- **`encoder-quadrature-extension`:** Terdaftar sebagai interface ekstensi (`driverStatus: 'extension_interface'`) dan **diblokir** oleh validator karena belum memiliki implementasi dekoder A/B di firmware saat ini.

### Sensor & Komunikasi
- **MPU6050 (`imu-mpu6050`):** I2C `0x68`, integrasi Gyro Z dengan kalibrasi bias saat boot.
- **Ultrasonic (`distance-ultrasonic-trig-echo`):** `TRIG` (`OUTPUT`) + `ECHO` (`INPUT`, tanpa `INPUT_PULLDOWN` pada AVR).
- **UART/USB Serial (`comm-uart-serial`):** Didukung pada AVR dan ESP32 (Protocol v1).
- **MQTT over TLS (`comm-mqtt-esp32`):** Khusus keluarga ESP32; diblokir pada Arduino AVR.

---

## 4. Persyaratan Wiring & Level Tegangan
1. **Arduino Uno / Nano (5V Logic):**
   - `ATmega328P` hanya mendukung `INPUT` dan `INPUT_PULLUP` (tidak ada `INPUT_PULLDOWN`).
   - Breakout MPU6050 (chip 3.3V) harus memiliki regulator 3.3V dan level shifting I2C yang aman untuk 5V.
   - `A6` dan `A7` pada Arduino Nano adalah **analog-only** (tidak tersedia pada Arduino Uno; tidak dapat dipakai untuk digital I/O).
   - Penggunaan `Servo.h` pada AVR memakai Timer1 dan menonaktifkan PWM pada `D9` dan `D10`.
2. **ESP32 Family (3.3V Logic):**
   - Sensor ultrasonik 5V (HC-SR04) **wajib** memakai pembagi tegangan / level shifter `5V → 3.3V` pada pin `ECHO`.
   - Pada ESP32 klasik, **GPIO34–39** bersifat *input-only* dan **tidak memiliki resistor internal pull-up/pull-down** — wajib memakai pull-up/pull-down eksternal atau driver push-pull yang jelas.
   - Hindari beban eksternal yang menarik **strapping / boot-sensitive pins** saat boot/reset (ESP32: `GPIO0/2/5/12/15`; ESP32-S3: `GPIO0/3/45/46`; ESP32-C3: `GPIO2/8/9`; ESP32-C6: `GPIO4/5/8/9/15`).

---

## 5. Cara Menjalankan Pengujian Secara Lokal

```bash
# 1. Jalankan seluruh unit & regression test aplikasi (51 test)
npm test

# 2. Jalankan automated compile-validation lintas 7 board target via arduino-cli
npm run test:compile
```

Jika `arduino-cli` tidak berada di `PATH`, atur variabel lingkungan `ARDUINO_CLI` ke lokasi biner `arduino-cli` Anda. Untuk mengaktifkan kompilasi lokal `ESP32-C3` dan `ESP32-C6`, perbaiki/instal ulang paket core `esp32:esp32` melalui `arduino-cli core install esp32:esp32`.
