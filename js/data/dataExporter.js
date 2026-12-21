import { PROJECT_SCHEMA_VERSION } from './projectSchema.js';

/**
 * Metadata-Rich CSV & JSON Engineering Data Exporters (Phase 5).
 * Every export explicitly embeds timestamp, project name, data source classification,
 * MCU profile, execution status, units, and schema version.
 */

function csvHeader({ projectName, dataSource, mcuProfile, status, units }) {
  return [
    `# Project: ${projectName || 'Untitled'}`,
    `# Timestamp: ${new Date().toISOString()}`,
    `# DataSource: ${dataSource}`,
    `# MCUProfile: ${mcuProfile || 'N/A'}`,
    `# ExecutionStatus: ${status || 'N/A'}`,
    `# Units: ${units}`,
    `# SchemaVersion: ${PROJECT_SCHEMA_VERSION}`
  ];
}

export function exportTrajectoryCsv({ projectName, trajectory, hwConfig }) {
  const header = csvHeader({
    projectName,
    dataSource: 'PLANNED_TRAJECTORY',
    mcuProfile: hwConfig?.boardId || 'N/A',
    status: trajectory ? 'valid' : 'unavailable',
    units: 't:s, x:cm, y:cm, heading:deg, v:cm/s, a:cm/s2, omega:deg/s, alpha:deg/s2, wL:rad/s, wR:rad/s'
  });

  const rows = [
    ...header,
    't_s,x_cm,y_cm,heading_deg,v_cm_s,a_cm_s2,omega_deg_s,alpha_deg_s2,wL_rad_s,wR_rad_s,mode'
  ];

  if (trajectory && trajectory.samples) {
    for (const s of trajectory.samples) {
      rows.push([
        s.t.toFixed(4),
        s.x.toFixed(3),
        s.y.toFixed(3),
        s.headingDeg.toFixed(2),
        s.v.toFixed(3),
        s.a.toFixed(3),
        s.wDeg.toFixed(3),
        s.alphaDeg.toFixed(3),
        s.wL.toFixed(4),
        s.wR.toFixed(4),
        s.mode
      ].join(','));
    }
  }
  return rows.join('\n');
}

export function exportSimulationLogCsv({ projectName, simSnapshot, hwConfig }) {
  const state = simSnapshot?.state;
  const header = csvHeader({
    projectName,
    dataSource: 'SIMULATED_TRAJECTORY (NOT_PHYSICAL_HARDWARE)',
    mcuProfile: hwConfig?.boardId || 'N/A',
    status: state ? state.status : 'idle',
    units: 't:s, x:cm, y:cm, theta:rad, theta_deg:deg'
  });

  const rows = [...header, 't_s,x_cm,y_cm,theta_rad,theta_deg'];
  if (state && state.trail) {
    for (const pt of state.trail) {
      const deg = (pt.thetaRad * 180) / Math.PI;
      rows.push([
        pt.t.toFixed(4),
        pt.x.toFixed(3),
        pt.y.toFixed(3),
        pt.thetaRad.toFixed(5),
        deg.toFixed(2)
      ].join(','));
    }
  }
  return rows.join('\n');
}

export function exportTelemetryCsv({ projectName, parsedLog, logSource = 'manual_import', hwConfig }) {
  const header = csvHeader({
    projectName,
    dataSource: `TELEMETRY_${String(logSource).toUpperCase()}`,
    mcuProfile: hwConfig?.boardId || 'N/A',
    status: parsedLog && parsedLog.validLines > 0 ? 'parsed' : 'empty',
    units: 't:ms, x:cm, y:cm, yaw:deg, front:cm'
  });

  const rows = [...header, 't_ms,x_cm,y_cm,yaw_deg,front_cm'];
  if (parsedLog && parsedLog.records) {
    for (const r of parsedLog.records) {
      rows.push([
        Number.isFinite(r.t) ? r.t : '',
        r.x.toFixed(2),
        r.y.toFixed(2),
        Number.isFinite(r.yaw) ? r.yaw.toFixed(2) : '',
        Number.isFinite(r.front) ? r.front.toFixed(2) : ''
      ].join(','));
    }
  }
  return rows.join('\n');
}

export function exportHardwareBuildCsv({ projectName, hwConfig, hwValidation }) {
  const header = csvHeader({
    projectName,
    dataSource: 'HARDWARE_CONFIGURATION_AND_VALIDATION',
    mcuProfile: hwConfig?.boardId || 'N/A',
    status: hwValidation ? hwValidation.status : 'UNKNOWN',
    units: 'memory:bytes'
  });

  const rows = [...header, 'category,key,value,provenance_or_status'];
  rows.push(`board,family,${hwConfig?.familyId || ''},configured`);
  rows.push(`board,boardId,${hwConfig?.boardId || ''},configured`);
  rows.push(`board,fqbn,${hwConfig?.fqbn || ''},configured`);
  rows.push(`validation,status,${hwValidation?.status || ''},validator`);
  rows.push(`validation,physical_hardware_test,NOT_TESTED,unverified`);

  if (hwValidation?.resourceEstimate) {
    const r = hwValidation.resourceEstimate;
    rows.push(`resource,flash_limit_bytes,${r.flashLimitBytes},board_profile`);
    rows.push(`resource,sram_limit_bytes,${r.sramLimitBytes},board_profile`);
    rows.push(`resource,estimated_sram_bytes,${r.estimatedSramBytes},estimated_not_compiler`);
  }

  for (const [role, pin] of Object.entries(hwConfig?.pins || {})) {
    const prov = hwConfig?.pinProvenance?.[role] || 'assumption';
    rows.push(`pin,${role},${pin},${prov}`);
  }

  return rows.join('\n');
}

export function exportProjectJsonString(projectRecord) {
  return JSON.stringify(projectRecord, null, 2);
}
