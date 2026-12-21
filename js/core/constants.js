export const ARENA_CM = 122;

export const DEFAULT_START = { x: 108, y: 15 };
export const DEFAULT_GOAL = { x: 16, y: 106 };
export const DEFAULT_HEADING = 2; // Barat
export const DEFAULT_CELL_CM = 2;

export const GOAL_PRESETS = {
  g1: { x: 16, y: 106 },
  g2: { x: 106, y: 106 }
};

export const DEFAULT_WALL_SEGMENTS = [
  [0, 90, 32, 90],
  [30, 67, 92, 67],
  [30, 35, 30, 67],
  [90, 32, 122, 32]
];

export const DIRECTIONS = ['Timur', 'Utara', 'Barat', 'Selatan'];
export const DIRECTION_DEGREES = [0, 90, 180, -90];
export const DIR_VECTORS = [
  [1, 0],
  [0, 1],
  [-1, 0],
  [0, -1]
];

export const TURN_LABELS = {
  0: 'Lurus',
  90: 'Belok Kiri (CCW)',
  '-90': 'Belok Kanan (CW)',
  180: 'Putar Balik (180°)'
};

export const TRAJECTORY_ASSUMPTIONS = [
  'Profil kecepatan linear (trapesium/segitiga) diasumsikan simetris dengan kecepatan awal dan akhir nol pada setiap segmen.',
  'Belokan dimodelkan sebagai pivot turn di tempat (v = 0) menggunakan batas kecepatan sudut ω dan percepatan sudut α (asumsi/konfigurabel).',
  'Mode Arc Turn hanya ditampilkan sebagai referensi kinematika dan belum diasumsikan dapat dieksekusi oleh robot fisik sebelum verifikasi hardware.',
  'Efek slip roda, inersia beban aktual, dan deadzone PWM belum dimodelkan hingga kalibrasi fisik Phase 3.'
];

export const GRID_RESOLUTIONS = [1, 2, 4];

export const PARAM_GROUPS = [
  'Dimensi & Margin',
  'Roda & Encoder',
  'Profil Gerak & A*'
];

export const PARAM_SCHEMA = [
  {
    id: 'rw',
    group: 'Dimensi & Margin',
    label: 'Lebar robot',
    unit: 'cm',
    defaultVal: 12,
    min: 1,
    max: 60,
    step: 0.5,
    integer: false
  },
  {
    id: 'rl',
    group: 'Dimensi & Margin',
    label: 'Panjang robot',
    unit: 'cm',
    defaultVal: 14,
    min: 1,
    max: 60,
    step: 0.5,
    integer: false
  },
  {
    id: 'mg',
    group: 'Dimensi & Margin',
    label: 'Margin aman',
    unit: 'cm',
    defaultVal: 1,
    min: 0,
    max: 30,
    step: 0.5,
    integer: false
  },
  {
    id: 'rr',
    group: 'Roda & Encoder',
    label: 'Radius roda r',
    unit: 'cm',
    defaultVal: 3.25,
    min: 0.5,
    max: 30,
    step: 0.05,
    integer: false
  },
  {
    id: 'LL',
    group: 'Roda & Encoder',
    label: 'Jarak roda L',
    unit: 'cm',
    defaultVal: 13,
    min: 1,
    max: 60,
    step: 0.5,
    integer: false
  },
  {
    id: 'ppr',
    group: 'Roda & Encoder',
    label: 'Pulsa encoder/putaran',
    unit: 'ppr',
    defaultVal: 20,
    min: 1,
    max: 10000,
    step: 1,
    integer: true
  },
  {
    id: 'tp',
    group: 'Profil Gerak & A*',
    label: 'Penalti belokan',
    unit: 'sel',
    defaultVal: 3,
    min: 0,
    max: 100,
    step: 0.5,
    integer: false
  },
  {
    id: 'vm',
    group: 'Profil Gerak & A*',
    label: 'V maks',
    unit: 'cm/s',
    defaultVal: 20,
    min: 1,
    max: 300,
    step: 1,
    integer: false
  },
  {
    id: 'ac',
    group: 'Profil Gerak & A*',
    label: 'Percepatan',
    unit: 'cm/s²',
    defaultVal: 40,
    min: 1,
    max: 1000,
    step: 1,
    integer: false
  },
  {
    id: 'wm',
    group: 'Profil Gerak & A*',
    label: 'Kecepatan belok',
    unit: '°/s',
    defaultVal: 90,
    min: 1,
    max: 720,
    step: 5,
    integer: false
  },
  {
    id: 'aw',
    group: 'Profil Gerak & A*',
    label: 'Percepatan sudut α',
    unit: '°/s²',
    defaultVal: 180,
    min: 10,
    max: 3600,
    step: 10,
    integer: false,
    assumption: true
  }
];

export function getDefaultParams() {
  const out = {};
  for (const field of PARAM_SCHEMA) {
    out[field.id] = field.defaultVal;
  }
  return out;
}

/**
 * Validate numeric robot, kinematic, and planner inputs.
 * Prevents negative edge weights (A* infinite loops) and zero/NaN divisions.
 */
export function validateParams(rawParams) {
  const params = {};
  const errors = {};

  for (const field of PARAM_SCHEMA) {
    const raw = rawParams[field.id];
    const str = raw === undefined || raw === null ? '' : String(raw).trim();
    const num = str === '' ? NaN : Number(str);

    if (!Number.isFinite(num)) {
      errors[field.id] = `${field.label} harus berupa angka valid.`;
      params[field.id] = field.defaultVal;
      continue;
    }

    if (num < field.min || num > field.max) {
      errors[field.id] = `${field.label} harus di antara ${field.min} dan ${field.max} ${field.unit}.`;
      params[field.id] = field.defaultVal;
      continue;
    }

    if (field.integer && !Number.isInteger(num)) {
      errors[field.id] = `${field.label} harus bilangan bulat.`;
      params[field.id] = field.defaultVal;
      continue;
    }

    params[field.id] = num;
  }

  return {
    valid: Object.keys(errors).length === 0,
    params,
    errors
  };
}
