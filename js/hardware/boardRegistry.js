/**
 * Multi-MCU Board Profile Registry (Phase 4).
 * Grounded in official AVR ATmega328P and Espressif ESP32/S2/S3/C3/C6 datasheets
 * and verified against installed arduino:avr (1.8.8) and esp32:esp32 (3.3.12) cores.
 * Extensible via registerBoardProfile() without modifying Robotics Core.
 */

export const MCU_FAMILIES = [
  {
    id: 'avr',
    name: 'Arduino AVR',
    framework: 'Arduino AVR Core',
    corePackage: 'arduino:avr',
    status: 'supported',
    priority: 1,
    notes: 'Target utama UAS Teknik Robot (Arduino Nano klasik ATmega328P).'
  },
  {
    id: 'esp32',
    name: 'ESP32 Family (Espressif)',
    framework: 'Arduino-ESP32 Core 3.x',
    corePackage: 'esp32:esp32',
    status: 'supported',
    priority: 2,
    notes: 'Platform tambahan utama mencakup ESP32, ESP32-S2, ESP32-S3, ESP32-C3, dan ESP32-C6.'
  },
  {
    id: 'stm32',
    name: 'STM32 (Extension Ready)',
    framework: 'STM32duino',
    corePackage: 'STMicroelectronics:stm32',
    status: 'planned',
    priority: 3,
    notes: 'Arsitektur adapter siap diperluas tanpa mengubah Robotics Core.'
  },
  {
    id: 'rp2040',
    name: 'RP2040 (Extension Ready)',
    framework: 'arduino-pico / Mbed',
    corePackage: 'rp2040:rp2040',
    status: 'planned',
    priority: 3,
    notes: 'Arsitektur adapter siap diperluas tanpa mengubah Robotics Core.'
  }
];

const BUILTIN_BOARDS = [
  {
    id: 'arduino-nano-atmega328p',
    name: 'Arduino Nano (Classic ATmega328P)',
    family: 'avr',
    mcu: 'ATmega328P',
    architecture: 'AVR 8-bit',
    clockMHz: 16,
    logicVoltage: 5.0,
    framework: 'Arduino AVR Core',
    fqbn: 'arduino:avr:nano:cpu=atmega328',
    alternateFqbns: [
      { label: 'ATmega328P (New Bootloader)', fqbn: 'arduino:avr:nano:cpu=atmega328' },
      { label: 'ATmega328P (Old Bootloader)', fqbn: 'arduino:avr:nano:cpu=atmega328old' }
    ],
    notes: 'Arduino Nano klasik (berbeda dari Nano Every / Nano ESP32). Wajib memperhatikan batas SRAM 2 KB dan Timer1 jika memakai Servo.',
    memory: {
      flashBytes: 30720, // 32 KB minus 2 KB bootloader
      sramBytes: 2048,
      eepromBytes: 1024
    },
    peripherals: {
      uartCount: 1,
      i2cCount: 1,
      spiCount: 1,
      pwmMode: 'analogWrite',
      maxHardwareInterrupts: 2,
      wifi: false,
      ble: false,
      classicBt: false,
      zigbeeThread: false
    },
    pins: {
      digital: ['D2', 'D3', 'D4', 'D5', 'D6', 'D7', 'D8', 'D9', 'D10', 'D11', 'D12', 'D13', 'A0', 'A1', 'A2', 'A3', 'A4', 'A5'],
      analogOnly: ['A6', 'A7'],
      inputOnly: ['A6', 'A7'],
      noInternalPull: ['A6', 'A7'],
      strappingPins: [],
      pwm: ['D3', 'D5', 'D6', 'D9', 'D10', 'D11'],
      externalInterrupt: ['D2', 'D3'],
      reservedSerial: ['D0', 'D1'],
      i2c: { sda: 'A4', scl: 'A5', remappable: false },
      timerConflicts: {
        servo: ['D9', 'D10'] // AVR Servo.h uses Timer1, disabling PWM on D9 and D10
      }
    },
    pinToArduinoMacro: {
      D2: '2', D3: '3', D4: '4', D5: '5', D6: '6', D7: '7',
      D8: '8', D9: '9', D10: '10', D11: '11', D12: '12', D13: '13',
      A0: 'A0', A1: 'A1', A2: 'A2', A3: 'A3', A4: 'A4', A5: 'A5', A6: 'A6', A7: 'A7'
    },
    defaultPinSuggestions: {
      encLeft: 'D2',
      encRight: 'D3',
      motorLeftPwm: 'D5',
      motorRightPwm: 'D6',
      motorLeftIn1: 'D7',
      motorLeftIn2: 'D8',
      motorRightIn1: 'D11',
      motorRightIn2: 'D12',
      motorStby: 'D4',
      usTrig: 'A0',
      usEcho: 'A1',
      imuSda: 'A4',
      imuScl: 'A5'
    }
  },
  {
    id: 'arduino-uno-atmega328p',
    name: 'Arduino Uno (ATmega328P — Optiboot)',
    family: 'avr',
    mcu: 'ATmega328P',
    architecture: 'AVR 8-bit',
    clockMHz: 16,
    logicVoltage: 5.0,
    framework: 'Arduino AVR Core',
    fqbn: 'arduino:avr:uno',
    notes: 'Arduino Uno R3 (ATmega328P dengan Optiboot 512 B; tidak memiliki pin A6/A7 seperti Nano). Tidak mendukung INPUT_PULLDOWN.',
    memory: {
      flashBytes: 32256, // 32 KB minus 512 B Optiboot
      sramBytes: 2048,
      eepromBytes: 1024
    },
    peripherals: {
      uartCount: 1,
      i2cCount: 1,
      spiCount: 1,
      pwmMode: 'analogWrite',
      maxHardwareInterrupts: 2,
      wifi: false,
      ble: false,
      classicBt: false,
      zigbeeThread: false
    },
    pins: {
      digital: ['D2', 'D3', 'D4', 'D5', 'D6', 'D7', 'D8', 'D9', 'D10', 'D11', 'D12', 'D13', 'A0', 'A1', 'A2', 'A3', 'A4', 'A5'],
      analogOnly: [],
      inputOnly: [],
      noInternalPull: [],
      strappingPins: [],
      pwm: ['D3', 'D5', 'D6', 'D9', 'D10', 'D11'],
      externalInterrupt: ['D2', 'D3'],
      reservedSerial: ['D0', 'D1'],
      i2c: { sda: 'A4', scl: 'A5', remappable: false },
      timerConflicts: {
        servo: ['D9', 'D10']
      }
    },
    pinToArduinoMacro: {
      D2: '2', D3: '3', D4: '4', D5: '5', D6: '6', D7: '7',
      D8: '8', D9: '9', D10: '10', D11: '11', D12: '12', D13: '13',
      A0: 'A0', A1: 'A1', A2: 'A2', A3: 'A3', A4: 'A4', A5: 'A5'
    },
    defaultPinSuggestions: {
      encLeft: 'D2',
      encRight: 'D3',
      motorLeftPwm: 'D5',
      motorRightPwm: 'D6',
      motorLeftIn1: 'D7',
      motorLeftIn2: 'D8',
      motorRightIn1: 'D11',
      motorRightIn2: 'D12',
      motorStby: 'D4',
      usTrig: 'A0',
      usEcho: 'A1',
      imuSda: 'A4',
      imuScl: 'A5'
    }
  },
  {
    id: 'esp32-devkit',
    name: 'ESP32 Dev Module (Xtensa Dual-Core)',
    family: 'esp32',
    mcu: 'ESP32',
    architecture: 'Xtensa LX6 Dual-Core 32-bit',
    clockMHz: 240,
    logicVoltage: 3.3,
    framework: 'Arduino-ESP32 3.x',
    fqbn: 'esp32:esp32:esp32',
    notes: 'GPIO34–39 hanya input (tidak mendukung output/internal pull-up). GPIO6–11 terhubung ke SPI Flash.',
    memory: {
      flashBytes: 1310720, // default 1.25 MB app partition
      sramBytes: 327680
    },
    peripherals: {
      uartCount: 3,
      i2cCount: 2,
      spiCount: 2,
      pwmMode: 'ledc',
      ledcChannels: 16,
      maxHardwareInterrupts: 32,
      wifi: true,
      ble: true,
      classicBt: true,
      zigbeeThread: false
    },
    pins: {
      digital: ['GPIO4', 'GPIO13', 'GPIO14', 'GPIO16', 'GPIO17', 'GPIO18', 'GPIO19', 'GPIO21', 'GPIO22', 'GPIO23', 'GPIO25', 'GPIO26', 'GPIO27', 'GPIO32', 'GPIO33', 'GPIO34', 'GPIO35', 'GPIO36', 'GPIO39'],
      analogOnly: [],
      inputOnly: ['GPIO34', 'GPIO35', 'GPIO36', 'GPIO39'],
      noInternalPull: ['GPIO34', 'GPIO35', 'GPIO36', 'GPIO39'],
      strappingPins: ['GPIO0', 'GPIO2', 'GPIO5', 'GPIO12', 'GPIO15'],
      pwm: ['GPIO4', 'GPIO13', 'GPIO14', 'GPIO16', 'GPIO17', 'GPIO18', 'GPIO19', 'GPIO21', 'GPIO22', 'GPIO23', 'GPIO25', 'GPIO26', 'GPIO27', 'GPIO32', 'GPIO33'],
      externalInterrupt: ['GPIO4', 'GPIO13', 'GPIO14', 'GPIO16', 'GPIO17', 'GPIO18', 'GPIO19', 'GPIO21', 'GPIO22', 'GPIO23', 'GPIO25', 'GPIO26', 'GPIO27', 'GPIO32', 'GPIO33', 'GPIO34', 'GPIO35', 'GPIO36', 'GPIO39'],
      reservedSerial: ['GPIO1', 'GPIO3'],
      i2c: { sda: 'GPIO21', scl: 'GPIO22', remappable: true },
      timerConflicts: {}
    },
    pinToArduinoMacro: {
      GPIO4: '4', GPIO13: '13', GPIO14: '14', GPIO16: '16', GPIO17: '17', GPIO18: '18',
      GPIO19: '19', GPIO21: '21', GPIO22: '22', GPIO23: '23', GPIO25: '25', GPIO26: '26',
      GPIO27: '27', GPIO32: '32', GPIO33: '33', GPIO34: '34', GPIO35: '35', GPIO36: '36', GPIO39: '39'
    },
    defaultPinSuggestions: {
      encLeft: 'GPIO34',
      encRight: 'GPIO35',
      motorLeftPwm: 'GPIO14',
      motorRightPwm: 'GPIO25',
      motorLeftIn1: 'GPIO33',
      motorLeftIn2: 'GPIO32',
      motorRightIn1: 'GPIO26',
      motorRightIn2: 'GPIO27',
      motorStby: 'GPIO13',
      usTrig: 'GPIO18',
      usEcho: 'GPIO19',
      usLeftTrig: 'GPIO16',
      usLeftEcho: 'GPIO17',
      usRightTrig: 'GPIO23',
      usRightEcho: 'GPIO4',
      imuSda: 'GPIO21',
      imuScl: 'GPIO22',
      imuInt: 'GPIO13'
    }
  },
  {
    id: 'esp32-s2-devkit',
    name: 'ESP32-S2 Dev Module (Single-Core, Wi-Fi Only)',
    family: 'esp32',
    mcu: 'ESP32-S2',
    architecture: 'Xtensa LX7 Single-Core 32-bit',
    clockMHz: 240,
    logicVoltage: 3.3,
    framework: 'Arduino-ESP32 3.x',
    fqbn: 'esp32:esp32:esp32s2',
    notes: 'Tidak memiliki Bluetooth/BLE (Wi-Fi only). Mendukung native USB OTG; 8 kanal LEDC PWM.',
    memory: {
      flashBytes: 1310720,
      sramBytes: 327680
    },
    peripherals: {
      uartCount: 2,
      i2cCount: 2,
      spiCount: 2,
      pwmMode: 'ledc',
      ledcChannels: 8,
      maxHardwareInterrupts: 36,
      wifi: true,
      ble: false,
      classicBt: false,
      zigbeeThread: false
    },
    pins: {
      digital: ['GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO11', 'GPIO12', 'GPIO13', 'GPIO14', 'GPIO15', 'GPIO16', 'GPIO17', 'GPIO18'],
      analogOnly: [],
      inputOnly: [],
      noInternalPull: [],
      strappingPins: ['GPIO0', 'GPIO45', 'GPIO46'],
      pwm: ['GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO11', 'GPIO12', 'GPIO13', 'GPIO14', 'GPIO15', 'GPIO16', 'GPIO17', 'GPIO18'],
      externalInterrupt: ['GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO11', 'GPIO12', 'GPIO13', 'GPIO14', 'GPIO15', 'GPIO16', 'GPIO17', 'GPIO18'],
      reservedSerial: ['GPIO43', 'GPIO44'],
      i2c: { sda: 'GPIO8', scl: 'GPIO9', remappable: true },
      timerConflicts: {}
    },
    pinToArduinoMacro: Object.fromEntries(Array.from({ length: 18 }, (_, i) => [`GPIO${i + 1}`, String(i + 1)])),
    defaultPinSuggestions: {
      encLeft: 'GPIO1',
      encRight: 'GPIO2',
      motorLeftPwm: 'GPIO3',
      motorRightPwm: 'GPIO4',
      motorLeftIn1: 'GPIO5',
      motorLeftIn2: 'GPIO6',
      motorRightIn1: 'GPIO7',
      motorRightIn2: 'GPIO10',
      motorStby: 'GPIO13',
      usTrig: 'GPIO11',
      usEcho: 'GPIO12',
      usLeftTrig: 'GPIO14',
      usLeftEcho: 'GPIO15',
      usRightTrig: 'GPIO16',
      usRightEcho: 'GPIO17',
      imuSda: 'GPIO8',
      imuScl: 'GPIO9'
    }
  },
  {
    id: 'esp32-s3-devkit',
    name: 'ESP32-S3 Dev Module (Dual-Core, Wi-Fi + BLE 5)',
    family: 'esp32',
    mcu: 'ESP32-S3',
    architecture: 'Xtensa LX7 Dual-Core 32-bit',
    clockMHz: 240,
    logicVoltage: 3.3,
    framework: 'Arduino-ESP32 3.x',
    fqbn: 'esp32:esp32:esp32s3',
    notes: 'Wi-Fi + BLE 5 (tanpa Classic Bluetooth). 8 kanal LEDC PWM, 512 KB SRAM internal.',
    memory: {
      flashBytes: 1310720,
      sramBytes: 524288
    },
    peripherals: {
      uartCount: 3,
      i2cCount: 2,
      spiCount: 2,
      pwmMode: 'ledc',
      ledcChannels: 8,
      maxHardwareInterrupts: 36,
      wifi: true,
      ble: true,
      classicBt: false,
      zigbeeThread: false
    },
    pins: {
      digital: ['GPIO1', 'GPIO2', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO11', 'GPIO12', 'GPIO13', 'GPIO14', 'GPIO15', 'GPIO16', 'GPIO17', 'GPIO18'],
      analogOnly: [],
      inputOnly: [],
      noInternalPull: [],
      strappingPins: ['GPIO0', 'GPIO3', 'GPIO45', 'GPIO46'],
      pwm: ['GPIO1', 'GPIO2', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO11', 'GPIO12', 'GPIO13', 'GPIO14', 'GPIO15', 'GPIO16', 'GPIO17', 'GPIO18'],
      externalInterrupt: ['GPIO1', 'GPIO2', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO11', 'GPIO12', 'GPIO13', 'GPIO14', 'GPIO15', 'GPIO16', 'GPIO17', 'GPIO18'],
      reservedSerial: ['GPIO43', 'GPIO44'],
      i2c: { sda: 'GPIO8', scl: 'GPIO9', remappable: true },
      timerConflicts: {}
    },
    pinToArduinoMacro: {
      GPIO1: '1', GPIO2: '2', GPIO4: '4', GPIO5: '5', GPIO6: '6', GPIO7: '7',
      GPIO8: '8', GPIO9: '9', GPIO10: '10', GPIO11: '11', GPIO12: '12', GPIO13: '13',
      GPIO14: '14', GPIO15: '15', GPIO16: '16', GPIO17: '17', GPIO18: '18'
    },
    defaultPinSuggestions: {
      encLeft: 'GPIO4',
      encRight: 'GPIO5',
      motorLeftPwm: 'GPIO6',
      motorRightPwm: 'GPIO7',
      motorLeftIn1: 'GPIO10',
      motorLeftIn2: 'GPIO11',
      motorRightIn1: 'GPIO12',
      motorRightIn2: 'GPIO13',
      motorStby: 'GPIO16',
      usTrig: 'GPIO14',
      usEcho: 'GPIO15',
      usLeftTrig: 'GPIO1',
      usLeftEcho: 'GPIO2',
      usRightTrig: 'GPIO17',
      usRightEcho: 'GPIO18',
      imuSda: 'GPIO8',
      imuScl: 'GPIO9'
    }
  },
  {
    id: 'esp32-c3-devkit',
    name: 'ESP32-C3 Dev Module (RISC-V, Compact GPIO)',
    family: 'esp32',
    mcu: 'ESP32-C3',
    architecture: 'RISC-V 32-bit Single-Core',
    clockMHz: 160,
    logicVoltage: 3.3,
    framework: 'Arduino-ESP32 3.x',
    fqbn: 'esp32:esp32:esp32c3',
    notes: 'Jumlah GPIO terbatas, hanya 1 bus I2C, 6 kanal LEDC PWM, Wi-Fi + BLE 5 (tanpa Classic BT). Hindari strapping pin GPIO2/8/9 jika memungkinkan.',
    memory: {
      flashBytes: 1310720,
      sramBytes: 409600
    },
    peripherals: {
      uartCount: 2,
      i2cCount: 1,
      spiCount: 1,
      pwmMode: 'ledc',
      ledcChannels: 6,
      maxHardwareInterrupts: 16,
      wifi: true,
      ble: true,
      classicBt: false,
      zigbeeThread: false
    },
    pins: {
      digital: ['GPIO0', 'GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO18', 'GPIO19', 'GPIO20', 'GPIO21'],
      analogOnly: [],
      inputOnly: [],
      noInternalPull: [],
      strappingPins: ['GPIO2', 'GPIO8', 'GPIO9'],
      pwm: ['GPIO0', 'GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10'],
      externalInterrupt: ['GPIO0', 'GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO8', 'GPIO9', 'GPIO10', 'GPIO18', 'GPIO19'],
      reservedSerial: ['GPIO20', 'GPIO21'],
      i2c: { sda: 'GPIO8', scl: 'GPIO9', remappable: true },
      timerConflicts: {}
    },
    pinToArduinoMacro: {
      GPIO0: '0', GPIO1: '1', GPIO2: '2', GPIO3: '3', GPIO4: '4', GPIO5: '5',
      GPIO6: '6', GPIO7: '7', GPIO8: '8', GPIO9: '9', GPIO10: '10', GPIO18: '18', GPIO19: '19', GPIO20: '20', GPIO21: '21'
    },
    defaultPinSuggestions: {
      encLeft: 'GPIO0',
      encRight: 'GPIO1',
      motorLeftPwm: 'GPIO2',
      motorRightPwm: 'GPIO3',
      motorLeftIn1: 'GPIO4',
      motorLeftIn2: 'GPIO5',
      motorRightIn1: 'GPIO6',
      motorRightIn2: 'GPIO7',
      motorStby: 'GPIO19',
      usTrig: 'GPIO10',
      usEcho: 'GPIO18',
      imuSda: 'GPIO8',
      imuScl: 'GPIO9'
    }
  },
  {
    id: 'esp32-c6-devkit',
    name: 'ESP32-C6 Dev Module (RISC-V, Wi-Fi 6 + BLE + 802.15.4)',
    family: 'esp32',
    mcu: 'ESP32-C6',
    architecture: 'RISC-V 32-bit Single-Core',
    clockMHz: 160,
    logicVoltage: 3.3,
    framework: 'Arduino-ESP32 3.x',
    fqbn: 'esp32:esp32:esp32c6',
    notes: 'Wi-Fi 6 + BLE 5 + IEEE 802.15.4 (Zigbee/Thread). 6 kanal LEDC PWM, 512 KB HP SRAM.',
    memory: {
      flashBytes: 1310720,
      sramBytes: 524288
    },
    peripherals: {
      uartCount: 2,
      i2cCount: 1,
      spiCount: 1,
      pwmMode: 'ledc',
      ledcChannels: 6,
      maxHardwareInterrupts: 22,
      wifi: true,
      ble: true,
      classicBt: false,
      zigbeeThread: true
    },
    pins: {
      digital: ['GPIO0', 'GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO10', 'GPIO11', 'GPIO15', 'GPIO18', 'GPIO19', 'GPIO20', 'GPIO21', 'GPIO22', 'GPIO23'],
      analogOnly: [],
      inputOnly: [],
      noInternalPull: [],
      strappingPins: ['GPIO4', 'GPIO5', 'GPIO8', 'GPIO9', 'GPIO15'],
      pwm: ['GPIO0', 'GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO10', 'GPIO11', 'GPIO15', 'GPIO18', 'GPIO19', 'GPIO20', 'GPIO21', 'GPIO22', 'GPIO23'],
      externalInterrupt: ['GPIO0', 'GPIO1', 'GPIO2', 'GPIO3', 'GPIO4', 'GPIO5', 'GPIO6', 'GPIO7', 'GPIO10', 'GPIO11', 'GPIO15', 'GPIO18', 'GPIO19', 'GPIO20', 'GPIO21', 'GPIO22', 'GPIO23'],
      reservedSerial: ['GPIO16', 'GPIO17'],
      i2c: { sda: 'GPIO6', scl: 'GPIO7', remappable: true },
      timerConflicts: {}
    },
    pinToArduinoMacro: {
      GPIO0: '0', GPIO1: '1', GPIO2: '2', GPIO3: '3', GPIO4: '4', GPIO5: '5',
      GPIO6: '6', GPIO7: '7', GPIO10: '10', GPIO11: '11', GPIO15: '15',
      GPIO18: '18', GPIO19: '19', GPIO20: '20', GPIO21: '21', GPIO22: '22', GPIO23: '23'
    },
    defaultPinSuggestions: {
      encLeft: 'GPIO0',
      encRight: 'GPIO1',
      motorLeftPwm: 'GPIO2',
      motorRightPwm: 'GPIO3',
      motorLeftIn1: 'GPIO4',
      motorLeftIn2: 'GPIO5',
      motorRightIn1: 'GPIO10',
      motorRightIn2: 'GPIO11',
      motorStby: 'GPIO20',
      usTrig: 'GPIO18',
      usEcho: 'GPIO19',
      usLeftTrig: 'GPIO20',
      usLeftEcho: 'GPIO21',
      usRightTrig: 'GPIO22',
      usRightEcho: 'GPIO23',
      imuSda: 'GPIO6',
      imuScl: 'GPIO7'
    }
  }
];

const customBoards = new Map();

export function registerBoardProfile(profile) {
  if (!profile || !profile.id || !profile.family) {
    throw new Error('Board profile requires unique id and family.');
  }
  customBoards.set(profile.id, profile);
}

export function listBoards(familyId = null) {
  const all = [...BUILTIN_BOARDS, ...customBoards.values()];
  return familyId ? all.filter((b) => b.family === familyId) : all;
}

export function getBoardById(boardId) {
  return BUILTIN_BOARDS.find((b) => b.id === boardId) || customBoards.get(boardId) || null;
}

export function getFamilyById(familyId) {
  return MCU_FAMILIES.find((f) => f.id === familyId) || null;
}
