import { getBoardById, getFamilyById } from './boardRegistry.js';
import { getComponentById } from './componentRegistry.js';

/**
 * Hardware Compatibility Validator (Phase 4).
 * Validates 11 mandatory hardware/resource gates before firmware generation:
 *   1. MCU & component compatibility (+ driver implementation status)
 *   2. Pin conflicts (duplicate pin assignment)
 *   3. Pin capability restrictions (input-only, analog-only, serial-reserved)
 *   4. PWM availability
 *   5. Timer conflicts (e.g., AVR Servo Timer1 vs D9/D10)
 *   6. External interrupt availability
 *   7. I2C / SPI / UART / Wi-Fi / BLE peripheral availability
 *   8. Voltage compatibility & level shifting requirements
 *   9. Flash & SRAM resource limits (estimated from board limits — clearly labeled!)
 *  10. Library dependencies
 *  11. Framework & board-core compatibility
 *
 * Returns status: 'PASS' | 'WARNING' | 'BLOCKED'.
 */
export function validateHardwareConfiguration(config, runtimeContext = {}) {
  const blockers = [];
  const warnings = [];
  const infos = [];
  const libraries = new Map();

  const board = getBoardById(config?.boardId);
  const family = board ? getFamilyById(board.family) : getFamilyById(config?.familyId);

  if (!board || !family) {
    return {
      status: 'BLOCKED',
      canGenerateFirmware: false,
      blockers: [{ code: 'UNKNOWN_BOARD', message: 'Board atau keluarga MCU tidak ditemukan di registry.' }],
      warnings: [],
      infos: [],
      libraries: [],
      resourceEstimate: null
    };
  }

  if (family.status !== 'supported') {
    blockers.push({
      code: 'UNSUPPORTED_FAMILY',
      message: `Keluarga MCU ${family.name} masih berstatus '${family.status}' dan belum memiliki platform adapter terimplementasi.`
    });
  }

  // Collect selected components
  const selectedIds = [
    config.components?.motor,
    config.components?.motorDriver,
    config.components?.encoder,
    config.components?.imu,
    config.components?.distanceSensor,
    config.components?.communication
  ].filter(Boolean);

  const selectedComponents = [];
  for (const id of selectedIds) {
    const comp = getComponentById(id);
    if (!comp) {
      blockers.push({
        code: 'UNKNOWN_COMPONENT',
        message: `Komponen '${id}' tidak terdaftar di Component Registry.`
      });
      continue;
    }
    selectedComponents.push(comp);
  }

  // 1. MCU & Component compatibility + driver implementation check + 10. Libraries
  let pwmRequired = 0;
  let intRequired = 0;
  let i2cRequired = 0;
  let uartRequired = 0;
  let usesServoTimer = false;

  for (const comp of selectedComponents) {
    if (!comp.supportedFamilies.includes(board.family)) {
      blockers.push({
        code: 'MCU_COMPONENT_INCOMPATIBLE',
        componentId: comp.id,
        message: `${comp.name} tidak mendukung keluarga MCU ${family.name}.`
      });
    }

    if (comp.driverStatus !== 'implemented') {
      blockers.push({
        code: 'DRIVER_NOT_IMPLEMENTED',
        componentId: comp.id,
        message: `${comp.name} berstatus '${comp.driverStatus}' — belum memiliki driver terimplementasi di Phase 4 sehingga firmware tidak dapat diklaim kompatibel.`
      });
    }

    for (const req of comp.peripheralRequirements || []) {
      if (req === 'wifi' && !board.peripherals.wifi) {
        blockers.push({
          code: 'PERIPHERAL_UNAVAILABLE',
          componentId: comp.id,
          message: `${comp.name} membutuhkan Wi-Fi, tetapi ${board.name} tidak memiliki periferal Wi-Fi.`
        });
      }
      if (req === 'ble' && !board.peripherals.ble) {
        blockers.push({
          code: 'PERIPHERAL_UNAVAILABLE',
          componentId: comp.id,
          message: `${comp.name} membutuhkan Bluetooth LE (BLE), tetapi ${board.name} tidak memiliki BLE.`
        });
      }
      if (req === 'timer_servo') {
        usesServoTimer = true;
      }
      if (req.startsWith('pwm:')) pwmRequired += Number(req.split(':')[1]) || 0;
      if (req.startsWith('interrupt:')) intRequired += Number(req.split(':')[1]) || 0;
      if (req.startsWith('i2c:')) i2cRequired += Number(req.split(':')[1]) || 0;
      if (req.startsWith('uart:')) uartRequired += Number(req.split(':')[1]) || 0;
    }

    for (const lib of comp.libraries || []) {
      libraries.set(lib.name, lib);
    }

    // 8. Voltage compatibility & level shifting checks
    if (board.logicVoltage >= 4.5 && comp.voltage?.requiresLevelShiftOn5V) {
      warnings.push({
        code: 'VOLTAGE_LEVEL_SHIFT_5V',
        componentId: comp.id,
        message: `${comp.name} bekerja pada 3.3V sedangkan ${board.name} 5V. Pastikan modul breakout memiliki regulator 3.3V dan level shifter I2C aman.`
      });
    }
    if (board.logicVoltage <= 3.6 && comp.voltage?.requiresLevelShiftOn3V3) {
      warnings.push({
        code: 'VOLTAGE_LEVEL_SHIFT_3V3',
        componentId: comp.id,
        message: `${comp.name} mengeluarkan sinyal 5V (ECHO) sedangkan ${board.name} bekerja pada 3.3V. Wajib gunakan pembagi tegangan / level shifter 5V→3.3V.`
      });
    }
  }

  // 7. Peripheral count availability
  if (i2cRequired > board.peripherals.i2cCount) {
    blockers.push({
      code: 'I2C_UNAVAILABLE',
      message: `Konfigurasi membutuhkan ${i2cRequired} bus I2C, tetapi ${board.name} hanya memiliki ${board.peripherals.i2cCount}.`
    });
  }
  if (uartRequired > board.peripherals.uartCount) {
    blockers.push({
      code: 'UART_UNAVAILABLE',
      message: `Konfigurasi membutuhkan ${uartRequired} UART, tetapi ${board.name} hanya memiliki ${board.peripherals.uartCount}.`
    });
  }
  if (pwmRequired > board.pins.pwm.length) {
    blockers.push({
      code: 'PWM_CHANNELS_EXCEEDED',
      message: `Konfigurasi membutuhkan ${pwmRequired} kanal PWM, melebihi kapasitas pin PWM ${board.name} (${board.pins.pwm.length}).`
    });
  }
  if (intRequired > board.peripherals.maxHardwareInterrupts) {
    blockers.push({
      code: 'INTERRUPT_LIMIT_EXCEEDED',
      message: `Konfigurasi membutuhkan ${intRequired} external interrupt, melebihi batas hardware ${board.name} (${board.peripherals.maxHardwareInterrupts}).`
    });
  }

  // 2, 3, 4, 5, 6. Pin mapping, duplicates, capability & timer conflict validation
  const pins = config.pins || {};
  const assignedPins = new Map(); // pinName -> [roleLabels]
  const allValidPins = new Set([...board.pins.digital, ...(board.pins.analogOnly || [])]);

  for (const comp of selectedComponents) {
    for (const pinReq of comp.pinRequirements || []) {
      const assigned = (pins[pinReq.role] || '').trim();
      if (!assigned) {
        blockers.push({
          code: 'PIN_UNASSIGNED',
          role: pinReq.role,
          message: `Pin '${pinReq.label}' (${pinReq.role}) belum dipetakan.`
        });
        continue;
      }

      if (!allValidPins.has(assigned)) {
        blockers.push({
          code: 'PIN_INVALID_FOR_BOARD',
          role: pinReq.role,
          pin: assigned,
          message: `Pin '${assigned}' (${pinReq.label}) bukan pin valid pada ${board.name}.`
        });
        continue;
      }

      if (board.pins.reservedSerial.includes(assigned)) {
        blockers.push({
          code: 'PIN_RESERVED_SERIAL',
          role: pinReq.role,
          pin: assigned,
          message: `Pin '${assigned}' (${pinReq.label}) dicadangkan untuk UART/Serial USB pada ${board.name}.`
        });
      }

      // Duplicate pin detection
      if (!assignedPins.has(assigned)) {
        assignedPins.set(assigned, []);
      }
      assignedPins.get(assigned).push(pinReq.label);

      // Capability checks
      const isAnalogOnly = (board.pins.analogOnly || []).includes(assigned);
      const isInputOnly = (board.pins.inputOnly || []).includes(assigned);

      if (pinReq.capability === 'digital_out' || pinReq.capability === 'pwm') {
        if (isAnalogOnly || isInputOnly) {
          blockers.push({
            code: 'PIN_INPUT_ONLY',
            role: pinReq.role,
            pin: assigned,
            message: `Pin '${assigned}' pada ${board.name} hanya mendukung input (tidak dapat digunakan sebagai output '${pinReq.label}').`
          });
        }
      }

      if (pinReq.capability === 'digital_in' && isAnalogOnly) {
        blockers.push({
          code: 'PIN_ANALOG_ONLY',
          role: pinReq.role,
          pin: assigned,
          message: `Pin '${assigned}' pada ${board.name} adalah analog-only (tidak mendukung digitalRead/pulseIn untuk '${pinReq.label}').`
        });
      }

      if (pinReq.capability === 'pwm' && !board.pins.pwm.includes(assigned)) {
        blockers.push({
          code: 'PIN_NO_PWM',
          role: pinReq.role,
          pin: assigned,
          message: `Pin '${assigned}' (${pinReq.label}) tidak mendukung hardware PWM pada ${board.name}.`
        });
      }

      if (pinReq.capability === 'interrupt' && !board.pins.externalInterrupt.includes(assigned)) {
        blockers.push({
          code: 'PIN_NO_INTERRUPT',
          role: pinReq.role,
          pin: assigned,
          message: `Pin '${assigned}' (${pinReq.label}) tidak mendukung hardware external interrupt pada ${board.name} (gunakan ${board.pins.externalInterrupt.slice(0, 4).join(', ')}).`
        });
      }

      if (pinReq.capability === 'i2c_sda' && !board.pins.i2c.remappable && assigned !== board.pins.i2c.sda) {
        blockers.push({
          code: 'PIN_I2C_FIXED',
          role: pinReq.role,
          pin: assigned,
          message: `I2C SDA pada ${board.name} bersifat tetap di ${board.pins.i2c.sda} (bukan ${assigned}).`
        });
      }

      if (pinReq.capability === 'i2c_scl' && !board.pins.i2c.remappable && assigned !== board.pins.i2c.scl) {
        blockers.push({
          code: 'PIN_I2C_FIXED',
          role: pinReq.role,
          pin: assigned,
          message: `I2C SCL pada ${board.name} bersifat tetap di ${board.pins.i2c.scl} (bukan ${assigned}).`
        });
      }

      // 5. Timer conflict check (e.g., AVR Servo Timer1 disables PWM on D9/D10)
      if (usesServoTimer && pinReq.capability === 'pwm' && (board.pins.timerConflicts?.servo || []).includes(assigned)) {
        blockers.push({
          code: 'TIMER_CONFLICT',
          role: pinReq.role,
          pin: assigned,
          message: `Konflik Timer1 pada ${board.name}: Servo menonaktifkan PWM pada pin ${assigned} (${pinReq.label}).`
        });
      }

      // Strapping / boot-sensitive pin warning (ESP32 family)
      if ((board.pins.strappingPins || []).includes(assigned)) {
        warnings.push({
          code: 'STRAPPING_PIN_BOOT_RISK',
          role: pinReq.role,
          pin: assigned,
          message: `Pin '${assigned}' (${pinReq.label}) adalah strapping/boot-sensitive pin pada ${board.name}. Pastikan rangkaian eksternal tidak menarik level pin saat boot/reset.`
        });
      }

      // External pull-up/pull-down requirement (e.g. ESP32 GPIO34-39)
      if ((board.pins.noInternalPull || []).includes(assigned) && (pinReq.needsPull || pinReq.capability === 'interrupt' || pinReq.capability === 'digital_in')) {
        warnings.push({
          code: 'EXTERNAL_PULL_REQUIRED',
          role: pinReq.role,
          pin: assigned,
          message: `Pin '${assigned}' (${pinReq.label}) pada ${board.name} tidak memiliki resistor internal pull-up/pull-down. Wajib gunakan pull-up/pull-down eksternal atau output push-pull yang jelas.`
        });
      }
    }
  }

  // Encoder PPR & single-channel odometry validation
  if (config.components?.encoder === 'encoder-photoelectric-single') {
    const ppr = runtimeContext.params?.ppr;
    if (ppr !== undefined && (!Number.isFinite(Number(ppr)) || Number(ppr) <= 0 || Number(ppr) > 10000)) {
      blockers.push({
        code: 'INVALID_ENCODER_PPR',
        message: `Nilai encoder PPR (${ppr}) tidak valid. Harus angka positif (1–10000) sesuai piringan/rasio gearbox terukur.`
      });
    } else {
      infos.push({
        code: 'ENCODER_SINGLE_CHANNEL_NOTE',
        message: config.sensors?.encoderMode === 'single_right'
          ? 'Mode encoder: Single-Right Only (encoder kiri belum diaktifkan; odometri hanya memakai encoder kanan, single-channel RISING bukan quadrature).'
          : 'Encoder memakai mode single-channel RISING (bukan quadrature A/B; tidak mendeteksi arah mundur). Verifikasi PPR terhadap poros roda (pasca-gearbox) sebelum uji lapangan.'
      });
    }
  }

  // Triple ultrasonic round-robin & mounting angle validation
  if (config.components?.distanceSensor === 'distance-ultrasonic-triple') {
    const lDeg = Number(config.sensors?.ultrasonicLeftDeg ?? 40);
    const rDeg = Number(config.sensors?.ultrasonicRightDeg ?? -40);
    if (!Number.isFinite(lDeg) || !Number.isFinite(rDeg) || Math.abs(lDeg) > 90 || Math.abs(rDeg) > 90) {
      blockers.push({
        code: 'INVALID_SENSOR_ANGLE',
        message: `Sudut ultrasonik kiri (${lDeg}°) / kanan (${rDeg}°) harus berada dalam rentang -90°..+90°.`
      });
    } else {
      infos.push({
        code: 'TRIPLE_ULTRASONIC_ROUND_ROBIN',
        message: `Array 3× HC-SR04 aktif (Kiri ${lDeg > 0 ? '+' : ''}${lDeg}°, Tengah 0°, Kanan ${rDeg > 0 ? '+' : ''}${rDeg}° — asumsi awal, ukur fisik dengan busur derajat). Pembacaan round-robin 50 ms mencegah acoustic crosstalk.`
      });
    }
  }

  for (const [pin, roles] of assignedPins.entries()) {
    if (roles.length > 1) {
      blockers.push({
        code: 'PIN_CONFLICT',
        pin,
        message: `Konflik pin '${pin}': dipakai bersamaan oleh ${roles.join(' dan ')}.`
      });
    }
  }

  // 9. Resource estimation (explicitly labeled as ESTIMATED vs compiler measured!)
  const waypointCount = Math.max(0, runtimeContext.waypointCount ?? 5);
  const waypointBytes = waypointCount * 8; // 2 floats (x, y) per waypoint
  // Base runtime SRAM budget estimate (stack + Wire + Serial + navigation structs) — NOT exact compiler output
  const estimatedSramBytes = board.family === 'avr'
    ? 640 + waypointBytes
    : 32768 + waypointBytes;
  const sramRatio = estimatedSramBytes / board.memory.sramBytes;

  const resourceEstimate = {
    source: 'estimated_from_board_profile',
    flashLimitBytes: board.memory.flashBytes,
    sramLimitBytes: board.memory.sramBytes,
    estimatedSramBytes,
    waypointCount,
    waypointStorage: board.family === 'avr' ? 'PROGMEM (Flash) + compact runtime buffer' : 'Flash / SRAM',
    sramPercentEstimate: Number((sramRatio * 100).toFixed(1)),
    note: 'Estimasi berbasis profil board. Angka pasti hanya diperoleh dari laporan kompilator arduino-cli.'
  };

  if (waypointCount > 64 && board.family === 'avr') {
    warnings.push({
      code: 'AVR_WAYPOINT_BUDGET',
      message: `Jumlah waypoint (${waypointCount}) cukup besar untuk ATmega328P; waypoint disimpan di PROGMEM agar SRAM 2 KB tetap aman.`
    });
  }

  if (sramRatio > 0.85) {
    blockers.push({
      code: 'SRAM_LIMIT_EXCEEDED',
      message: `Estimasi pemakaian SRAM (${estimatedSramBytes} B) melebihi ambang aman 85% dari kapasitas ${board.memory.sramBytes} B pada ${board.name}.`
    });
  } else if (sramRatio > 0.65) {
    warnings.push({
      code: 'SRAM_HIGH_USAGE',
      message: `Estimasi pemakaian SRAM (${resourceEstimate.sramPercentEstimate}%) mendekati batas ${board.memory.sramBytes} B pada ${board.name}.`
    });
  }

  // Provenance / physical verification reminder
  if (config.verificationStatus !== 'verified_physical') {
    warnings.push({
      code: 'HARDWARE_UNVERIFIED',
      message: 'Pemetaan pin dan model driver motor masih berstatus provisional/asumsi sampai rangkaian fisik robot diverifikasi.'
    });
  }

  // 11. Framework & board-core info
  infos.push({
    code: 'FRAMEWORK_INFO',
    message: `Target build: ${board.framework} | FQBN: ${config.fqbn || board.fqbn} | Core: ${family.corePackage}.`
  });

  const normalizedErrors = blockers.map((b) => ({ severity: 'ERROR', ...b }));
  const normalizedWarnings = warnings.map((w) => ({ severity: 'WARNING', ...w }));
  const normalizedInfos = infos.map((i) => ({ severity: 'INFO', ...i }));

  const status = normalizedErrors.length > 0 ? 'BLOCKED' : (normalizedWarnings.length > 0 ? 'WARNING' : 'PASS');

  return {
    status,
    canGenerateFirmware: normalizedErrors.length === 0,
    errors: normalizedErrors,
    blockers: normalizedErrors,
    warnings: normalizedWarnings,
    infos: normalizedInfos,
    libraries: Array.from(libraries.values()),
    resourceEstimate
  };
}
