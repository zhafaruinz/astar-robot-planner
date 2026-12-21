/**
 * Centralized Modular Hardware Component Registry (Phase 4).
 * Covers Motors, Motor Drivers, Encoders, IMUs, Distance Sensors, and Communication.
 * Never claims a specific driver/sensor is implemented unless driverStatus === 'implemented'.
 * Extensible via registerComponent() without modifying Robotics Core.
 */

export const COMPONENT_CATEGORIES = [
  { id: 'motor', label: 'Motors' },
  { id: 'motor_driver', label: 'Motor Drivers' },
  { id: 'encoder', label: 'Encoders' },
  { id: 'imu', label: 'IMUs' },
  { id: 'distance_sensor', label: 'Distance Sensors' },
  { id: 'communication', label: 'Communication' }
];

const BUILTIN_COMPONENTS = [
  // === MOTORS ===
  {
    id: 'motor-dc-generic',
    name: 'Generic Brushed DC Geared Motor (Pair)',
    category: 'motor',
    manufacturerModel: 'Generic (Model belum diverifikasi)',
    interface: 'H-Bridge PWM',
    supportedFamilies: ['avr', 'esp32', 'stm32', 'rp2040'],
    voltage: { minV: 3.0, maxV: 12.0, logicV: null, note: 'Disuplai melalui baterai & motor driver, BUKAN dari pin 5V/3.3V MCU.' },
    pinRequirements: [],
    peripheralRequirements: [],
    libraries: [],
    configSchema: { minPwm: 90, maxPwm: 220 },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_generic'
  },
  {
    id: 'motor-servo-extension',
    name: 'Hobby Servo Motor (Extension)',
    category: 'motor',
    manufacturerModel: 'Generic PWM Servo',
    interface: '50 Hz PWM',
    supportedFamilies: ['avr', 'esp32'],
    voltage: { minV: 4.8, maxV: 6.0, logicV: 5.0, note: 'Pada AVR, Servo.h memakai Timer1 dan menonaktifkan PWM D9/D10.' },
    pinRequirements: [{ role: 'servoSignal', label: 'Servo Signal', capability: 'pwm' }],
    peripheralRequirements: ['timer_servo'],
    libraries: [{ name: 'Servo (AVR) / ESP32Servo', required: true }],
    configSchema: { centerDeg: 90 },
    driverStatus: 'extension_interface',
    compatibilityStatus: 'extension_only'
  },
  {
    id: 'motor-stepper-extension',
    name: 'Stepper Motor (STEP/DIR Extension)',
    category: 'motor',
    manufacturerModel: 'Generic STEP/DIR',
    interface: 'STEP/DIR GPIO',
    supportedFamilies: ['avr', 'esp32', 'stm32', 'rp2040'],
    voltage: { minV: 8.0, maxV: 24.0, logicV: 3.3, note: 'Membutuhkan stepper driver eksternal.' },
    pinRequirements: [],
    peripheralRequirements: [],
    libraries: [],
    configSchema: {},
    driverStatus: 'extension_interface',
    compatibilityStatus: 'unsupported_in_phase4'
  },
  {
    id: 'motor-bldc-extension',
    name: 'BLDC Motor (ESC Extension Interface)',
    category: 'motor',
    manufacturerModel: 'Generic BLDC + ESC',
    interface: 'ESC PWM / DShot',
    supportedFamilies: ['esp32', 'stm32', 'rp2040'],
    voltage: { minV: 7.4, maxV: 24.0, logicV: 3.3, note: 'Interface ekstensi masa depan.' },
    pinRequirements: [],
    peripheralRequirements: [],
    libraries: [],
    configSchema: {},
    driverStatus: 'extension_interface',
    compatibilityStatus: 'unsupported_in_phase4'
  },

  // === MOTOR DRIVERS ===
  {
    id: 'driver-l293d',
    name: 'L293D Dual H-Bridge (1 kHz PWM + IN1/IN2 per Motor)',
    category: 'motor_driver',
    manufacturerModel: 'TI L293D Bipolar Quad Half-H Driver (tanpa pin STBY)',
    interface: '2× PWM (1 kHz) + 4× Digital Output',
    supportedFamilies: ['avr', 'esp32'],
    voltage: { minV: 4.5, maxV: 36.0, logicV: 5.0, tolerant3v3: true, note: 'Suplai logika VSS=5V (atau 3.3V sesuai modul), suplai motor VS=7–12V (drop bipolar ~1.4–2.5V). Gunakan PWM ~1 kHz.' },
    pinRequirements: [
      { role: 'motorLeftPwm', label: 'Motor Kiri ENA (PWM)', capability: 'pwm' },
      { role: 'motorLeftIn1', label: 'Motor Kiri IN1', capability: 'digital_out' },
      { role: 'motorLeftIn2', label: 'Motor Kiri IN2', capability: 'digital_out' },
      { role: 'motorRightPwm', label: 'Motor Kanan ENB (PWM)', capability: 'pwm' },
      { role: 'motorRightIn1', label: 'Motor Kanan IN3', capability: 'digital_out' },
      { role: 'motorRightIn2', label: 'Motor Kanan IN4', capability: 'digital_out' }
    ],
    peripheralRequirements: ['pwm:2'],
    libraries: [],
    configSchema: { pwmFreqHz: 1000, invertLeft: false, invertRight: false },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_driver'
  },
  {
    id: 'driver-generic-pwm-dir',
    name: 'Generic 3-Pin H-Bridge (PWM + IN1 + IN2 per Motor)',
    category: 'motor_driver',
    manufacturerModel: 'Interface generik 3-pin (mis. L293D / L298N — tidak mengontrol pin STBY)',
    interface: '2× PWM + 4× Digital Output',
    supportedFamilies: ['avr', 'esp32'],
    voltage: { minV: 3.3, maxV: 5.0, logicV: 5.0, tolerant3v3: true, note: 'Interface generik tanpa pin STBY. Untuk TB6612FNG gunakan profil TB6612FNG eksplisit.' },
    pinRequirements: [
      { role: 'motorLeftPwm', label: 'Motor Kiri PWM (ENA)', capability: 'pwm' },
      { role: 'motorLeftIn1', label: 'Motor Kiri IN1', capability: 'digital_out' },
      { role: 'motorLeftIn2', label: 'Motor Kiri IN2', capability: 'digital_out' },
      { role: 'motorRightPwm', label: 'Motor Kanan PWM (ENB)', capability: 'pwm' },
      { role: 'motorRightIn1', label: 'Motor Kanan IN3', capability: 'digital_out' },
      { role: 'motorRightIn2', label: 'Motor Kanan IN4', capability: 'digital_out' }
    ],
    peripheralRequirements: ['pwm:2'],
    libraries: [],
    configSchema: { pwmFreqHz: 1000, invertLeft: false, invertRight: false },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_generic'
  },
  {
    id: 'driver-tb6612fng',
    name: 'TB6612FNG Dual H-Bridge (PWM + IN1/IN2 + STBY)',
    category: 'motor_driver',
    manufacturerModel: 'Toshiba TB6612FNG (wajib pin STBY aktif-HIGH)',
    interface: '2× PWM + 4× Digital Output + 1× STBY Output',
    supportedFamilies: ['avr', 'esp32'],
    voltage: { minV: 2.7, maxV: 5.5, logicV: 3.3, tolerant5v: true, tolerant3v3: true, note: 'Pin STBY wajib dihubungkan ke GPIO output (HIGH saat ARMED, LOW saat DISARMED/safeStop).' },
    pinRequirements: [
      { role: 'motorLeftPwm', label: 'Motor Kiri PWMA', capability: 'pwm' },
      { role: 'motorLeftIn1', label: 'Motor Kiri AIN1', capability: 'digital_out' },
      { role: 'motorLeftIn2', label: 'Motor Kiri AIN2', capability: 'digital_out' },
      { role: 'motorRightPwm', label: 'Motor Kanan PWMB', capability: 'pwm' },
      { role: 'motorRightIn1', label: 'Motor Kanan BIN1', capability: 'digital_out' },
      { role: 'motorRightIn2', label: 'Motor Kanan BIN2', capability: 'digital_out' },
      { role: 'motorStby', label: 'TB6612FNG STBY (Enable)', capability: 'digital_out' }
    ],
    peripheralRequirements: ['pwm:2'],
    libraries: [],
    configSchema: { pwmFreqHz: 20000, requiresStby: true, invertLeft: false, invertRight: false },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_driver'
  },
  {
    id: 'driver-generic-in1-in2',
    name: 'Generic 2-Pin Dual-PWM Bridge (IN1/IN2 per Motor)',
    category: 'motor_driver',
    manufacturerModel: 'Generic (mis. kelas MX1508 / DRV8833 — verifikasi hardware)',
    interface: '4× PWM Output',
    supportedFamilies: ['avr', 'esp32'],
    voltage: { minV: 3.3, maxV: 5.0, logicV: 3.3, tolerant5v: true, note: 'Membutuhkan 4 pin PWM hardware (2 per motor).' },
    pinRequirements: [
      { role: 'motorLeftIn1', label: 'Motor Kiri IN1 (PWM)', capability: 'pwm' },
      { role: 'motorLeftIn2', label: 'Motor Kiri IN2 (PWM)', capability: 'pwm' },
      { role: 'motorRightIn1', label: 'Motor Kanan IN1 (PWM)', capability: 'pwm' },
      { role: 'motorRightIn2', label: 'Motor Kanan IN2 (PWM)', capability: 'pwm' }
    ],
    peripheralRequirements: ['pwm:4'],
    libraries: [],
    configSchema: { pwmFreqHz: 20000, invertLeft: false, invertRight: false },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_generic'
  },

  // === ENCODERS ===
  {
    id: 'encoder-photoelectric-single',
    name: 'Photoelectric / Incremental Encoder (1-Ch RISING per Wheel)',
    category: 'encoder',
    manufacturerModel: 'Generic Photoelectric Slot Disc (Single-Channel, BUKAN Quadrature)',
    interface: '2× External Interrupt Input (1-Ch RISING, tanpa arah B)',
    supportedFamilies: ['avr', 'esp32'],
    voltage: { minV: 3.3, maxV: 5.0, logicV: 5.0, tolerant3v3: true, note: 'Single-channel RISING saja (tidak mendeteksi arah mundur). Pada ESP32 3.3V, gunakan level shifter jika modul 5V; pin GPIO34–39 butuh pull-up/down eksternal.' },
    pinRequirements: [
      { role: 'encLeft', label: 'Encoder Kiri (INT)', capability: 'interrupt', needsPull: true },
      { role: 'encRight', label: 'Encoder Kanan (INT)', capability: 'interrupt', needsPull: true }
    ],
    peripheralRequirements: ['interrupt:2'],
    libraries: [],
    configSchema: {
      channelMode: 'single_channel',
      quadratureSupported: false,
      edgeMode: 'RISING',
      mountingLocation: 'wheel_shaft_post_gearbox',
      defaultPpr: 20
    },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_generic'
  },
  {
    id: 'encoder-quadrature-extension',
    name: 'Quadrature Encoder A/B (Extension — Belum Diimplementasikan)',
    category: 'encoder',
    manufacturerModel: 'Generic 2-Channel A/B Quadrature',
    interface: '4× Interrupt / PCNT Input',
    supportedFamilies: ['esp32'],
    voltage: { minV: 3.3, maxV: 5.0, logicV: 3.3, note: 'Membutuhkan dekoder A/B quadrature; belum tersedia pada firmware single-ISR saat ini.' },
    pinRequirements: [],
    peripheralRequirements: ['interrupt:4'],
    libraries: [],
    configSchema: { channelMode: 'quadrature_ab', quadratureSupported: true },
    driverStatus: 'extension_interface',
    compatibilityStatus: 'unsupported_in_phase4'
  },

  // === IMUs ===
  {
    id: 'imu-mpu6050',
    name: 'MPU6050 6-Axis IMU (I2C Gyro Z)',
    category: 'imu',
    manufacturerModel: 'InvenSense MPU-6050 (breakout e.g. GY-521)',
    interface: 'I2C (0x68 / 0x69)',
    supportedFamilies: ['avr', 'esp32'],
    voltage: {
      minV: 3.3,
      maxV: 3.3,
      logicV: 3.3,
      requiresLevelShiftOn5V: true,
      note: 'Chip MPU6050 bekerja pada 3.3V. Pada Arduino Nano 5V, pastikan modul breakout (mis. GY-521) memiliki regulator 3.3V dan level shifter / pull-up I2C aman.'
    },
    pinRequirements: [
      { role: 'imuSda', label: 'IMU I2C SDA', capability: 'i2c_sda' },
      { role: 'imuScl', label: 'IMU I2C SCL', capability: 'i2c_scl' }
    ],
    peripheralRequirements: ['i2c:1'],
    libraries: [{ name: 'Wire (Built-in)', required: true }],
    configSchema: { i2cAddr: '0x68', gyroScaleLsb: 131.0, calibSamples: 300 },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_driver'
  },
  {
    id: 'imu-bno055-extension',
    name: 'BNO055 9-DOF IMU (Extension)',
    category: 'imu',
    manufacturerModel: 'Bosch BNO055',
    interface: 'I2C',
    supportedFamilies: ['esp32', 'stm32', 'rp2040'],
    voltage: { minV: 3.3, maxV: 5.0, logicV: 3.3 },
    pinRequirements: [],
    peripheralRequirements: ['i2c:1'],
    libraries: [{ name: 'Adafruit BNO055', required: true }],
    configSchema: {},
    driverStatus: 'extension_interface',
    compatibilityStatus: 'unsupported_in_phase4'
  },

  // === DISTANCE SENSORS ===
  {
    id: 'distance-ultrasonic-trig-echo',
    name: 'Generic Ultrasonic Sensor (TRIG/ECHO)',
    category: 'distance_sensor',
    manufacturerModel: 'Generic TRIG/ECHO (mis. HC-SR04 — verifikasi model)',
    interface: '1× Digital Output (TRIG) + 1× Digital Input (ECHO)',
    supportedFamilies: ['avr', 'esp32'],
    voltage: {
      minV: 5.0,
      maxV: 5.0,
      logicV: 5.0,
      requiresLevelShiftOn3V3: true,
      note: 'Sensor 5V mengeluarkan sinyal 5V pada pin ECHO. Pada keluarga ESP32 (3.3V), WAJIB pembagi tegangan / level shifter 5V→3.3V pada ECHO.'
    },
    pinRequirements: [
      { role: 'usTrig', label: 'Ultrasonic TRIG', capability: 'digital_out' },
      { role: 'usEcho', label: 'Ultrasonic ECHO', capability: 'digital_in' }
    ],
    peripheralRequirements: [],
    libraries: [],
    configSchema: { stopDistanceCm: 10, samplePeriodMs: 60, timeoutUs: 12000 },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_generic'
  },
  {
    id: 'distance-ultrasonic-triple',
    name: 'Triple Ultrasonic Array — 3× HC-SR04 (Kiri, Tengah, Kanan)',
    category: 'distance_sensor',
    manufacturerModel: '3× HC-SR04 (Kiri +40°, Tengah 0°, Kanan -40° — Round-Robin)',
    interface: '3× TRIG (Digital Output) + 3× ECHO (Digital Input, Pembacaan Bergilir)',
    supportedFamilies: ['esp32'],
    voltage: {
      minV: 5.0,
      maxV: 5.0,
      logicV: 5.0,
      requiresLevelShiftOn3V3: true,
      note: 'Wajib pembagi tegangan / level shifter 5V→3.3V pada KETIGA pin ECHO (Kiri, Tengah, Kanan) sebelum masuk GPIO ESP32. Pembacaan bergilir 50 ms mencegah acoustic crosstalk.'
    },
    pinRequirements: [
      { role: 'usLeftTrig', label: 'Ultrasonik Kiri TRIG', capability: 'digital_out' },
      { role: 'usLeftEcho', label: 'Ultrasonik Kiri ECHO', capability: 'digital_in' },
      { role: 'usTrig', label: 'Ultrasonik Tengah TRIG', capability: 'digital_out' },
      { role: 'usEcho', label: 'Ultrasonik Tengah ECHO', capability: 'digital_in' },
      { role: 'usRightTrig', label: 'Ultrasonik Kanan TRIG', capability: 'digital_out' },
      { role: 'usRightEcho', label: 'Ultrasonik Kanan ECHO', capability: 'digital_in' }
    ],
    peripheralRequirements: [],
    libraries: [],
    configSchema: { stopDistanceCm: 10, roundRobinIntervalMs: 50, timeoutUs: 12000, leftDeg: 40, centerDeg: 0, rightDeg: -40 },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_driver'
  },
  {
    id: 'distance-vl53l0x-extension',
    name: 'VL53L0X ToF Laser Sensor (Extension)',
    category: 'distance_sensor',
    manufacturerModel: 'STMicroelectronics VL53L0X',
    interface: 'I2C',
    supportedFamilies: ['avr', 'esp32'],
    voltage: { minV: 2.8, maxV: 3.3, logicV: 3.3 },
    pinRequirements: [],
    peripheralRequirements: ['i2c:1'],
    libraries: [{ name: 'VL53L0X', required: true }],
    configSchema: {},
    driverStatus: 'extension_interface',
    compatibilityStatus: 'unsupported_in_phase4'
  },

  // === COMMUNICATION ===
  {
    id: 'comm-uart-serial',
    name: 'UART / USB Serial (Protocol v1)',
    category: 'communication',
    manufacturerModel: 'Built-in Hardware UART',
    interface: 'UART / Web Serial API',
    supportedFamilies: ['avr', 'esp32', 'stm32', 'rp2040'],
    voltage: { minV: 3.3, maxV: 5.0, logicV: null, note: 'Menggunakan port USB Serial bawaan board (115200 baud).' },
    pinRequirements: [],
    peripheralRequirements: ['uart:1'],
    libraries: [],
    configSchema: { baudRate: 115200, protocolVersion: '1.0' },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_driver'
  },
  {
    id: 'comm-wifi-esp32',
    name: 'Wi-Fi Telemetry (ESP32 Family Extension)',
    category: 'communication',
    manufacturerModel: 'On-chip Espressif Wi-Fi',
    interface: 'IEEE 802.11 b/g/n',
    supportedFamilies: ['esp32'],
    voltage: { minV: 3.3, maxV: 3.3, logicV: 3.3 },
    pinRequirements: [],
    peripheralRequirements: ['wifi'],
    libraries: [{ name: 'WiFi (ESP32 Built-in)', required: true }],
    configSchema: {},
    driverStatus: 'extension_interface',
    compatibilityStatus: 'unsupported_in_phase4'
  },
  {
    id: 'comm-ble-esp32',
    name: 'Bluetooth LE (BLE Extension)',
    category: 'communication',
    manufacturerModel: 'On-chip BLE',
    interface: 'BLE GATT',
    supportedFamilies: ['esp32'],
    voltage: { minV: 3.3, maxV: 3.3, logicV: 3.3 },
    pinRequirements: [],
    peripheralRequirements: ['ble'],
    libraries: [{ name: 'BLE (ESP32 Built-in)', required: true }],
    configSchema: {},
    driverStatus: 'extension_interface',
    compatibilityStatus: 'unsupported_in_phase4'
  },
  {
    id: 'comm-mqtt-esp32',
    name: 'MQTT over TLS (EMQX Cloud — ESP32 Only)',
    category: 'communication',
    manufacturerModel: 'WiFiClientSecure + PubSubClient (>= 2.8)',
    interface: 'MQTT 3.1.1 over TLS (Port 8883) + Local USB Serial Fallback',
    supportedFamilies: ['esp32'],
    voltage: { minV: 3.3, maxV: 3.3, logicV: 3.3, note: 'Menggunakan radio Wi-Fi on-chip ESP32 dan verifikasi CA TLS (tanpa setInsecure()).' },
    pinRequirements: [],
    peripheralRequirements: ['wifi'],
    libraries: [
      { name: 'WiFi (ESP32 Built-in)', required: true },
      { name: 'WiFiClientSecure (ESP32 Built-in)', required: true },
      { name: 'PubSubClient (>= 2.8)', required: true }
    ],
    configSchema: {
      brokerHost: 'y0a61260.ala.asia-southeast1.emqxsl.com',
      tlsPort: 8883,
      robotId: '001',
      protocolVersion: '1.0',
      keepaliveSec: 20
    },
    driverStatus: 'implemented',
    compatibilityStatus: 'verified_driver'
  }
];

const customComponents = new Map();

export function registerComponent(component) {
  if (!component || !component.id || !component.category) {
    throw new Error('Component requires unique id and category.');
  }
  customComponents.set(component.id, component);
}

export function listComponents(category = null) {
  const all = [...BUILTIN_COMPONENTS, ...customComponents.values()];
  return category ? all.filter((c) => c.category === category) : all;
}

export function getComponentById(id) {
  return BUILTIN_COMPONENTS.find((c) => c.id === id) || customComponents.get(id) || null;
}
