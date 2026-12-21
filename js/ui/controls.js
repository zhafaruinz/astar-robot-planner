import {
  PARAM_GROUPS,
  PARAM_SCHEMA
} from '../core/constants.js';

export function buildParameterForm(container, initialParams, onParamInput) {
  container.innerHTML = '';

  PARAM_GROUPS.forEach((groupName, groupIdx) => {
    const details = document.createElement('details');
    details.className = 'inspector-group';
    if (groupIdx === 0) {
      details.open = true;
    }

    const summary = document.createElement('summary');
    summary.textContent = groupName;
    details.appendChild(summary);

    const body = document.createElement('div');
    body.className = 'inspector-group-body';

    const grid = document.createElement('div');
    grid.className = 'param-grid';

    const fields = PARAM_SCHEMA.filter((f) => f.group === groupName);
    for (const field of fields) {
      const group = document.createElement('div');
      group.className = 'field-group';

      const label = document.createElement('label');
      label.className = 'field-label';
      label.setAttribute('for', `param-${field.id}`);
      label.textContent = field.label;

      if (field.assumption) {
        const tag = document.createElement('span');
        tag.className = 'tag-assumption';
        tag.textContent = 'asumsi';
        tag.title = 'Parameter asumsi/konfigurabel hingga diukur pada hardware fisik';
        label.appendChild(tag);
      }

      const wrap = document.createElement('div');
      wrap.className = 'input-wrap';
      wrap.id = `wrap-${field.id}`;

      const input = document.createElement('input');
      input.type = 'number';
      input.id = `param-${field.id}`;
      input.name = field.id;
      input.min = String(field.min);
      input.max = String(field.max);
      input.step = String(field.step);
      input.value = String(initialParams[field.id]);
      input.autocomplete = 'off';
      input.setAttribute('inputmode', 'decimal');

      const unit = document.createElement('span');
      unit.className = 'input-unit';
      unit.textContent = field.unit;

      const err = document.createElement('p');
      err.className = 'field-error';
      err.id = `err-${field.id}`;
      err.hidden = true;

      input.addEventListener('input', () => {
        onParamInput(field.id, input.value);
      });

      wrap.append(input, unit);
      group.append(label, wrap, err);
      grid.appendChild(group);
    }

    body.appendChild(grid);
    details.appendChild(body);
    container.appendChild(details);
  });
}

export function renderValidationErrors(errors) {
  for (const field of PARAM_SCHEMA) {
    const wrap = document.getElementById(`wrap-${field.id}`);
    const errEl = document.getElementById(`err-${field.id}`);
    const input = document.getElementById(`param-${field.id}`);
    if (!wrap || !errEl || !input) continue;

    const msg = errors[field.id];
    if (msg) {
      wrap.classList.add('is-invalid');
      input.setAttribute('aria-invalid', 'true');
      errEl.textContent = msg;
      errEl.hidden = false;
    } else {
      wrap.classList.remove('is-invalid');
      input.removeAttribute('aria-invalid');
      errEl.textContent = '';
      errEl.hidden = true;
    }
  }
}

export function renderAnalysisPanel(elements, planResult, trajectory, params) {
  const {
    kpiLength,
    kpiTime,
    kpiMaxVel,
    kpiMaxAcc,
    kpiTurns,
    kpiRotation,
    kinematicsBody,
    waypointBody,
    segmentBody
  } = elements;

  if (!planResult || !trajectory) {
    kpiLength.textContent = '--';
    kpiTime.textContent = '--';
    kpiMaxVel.textContent = '--';
    kpiMaxAcc.textContent = '--';
    kpiTurns.textContent = '--';
    kpiRotation.textContent = '--';
    kinematicsBody.innerHTML = '<tr><td colspan="2">Belum ada jalur yang valid.</td></tr>';
    waypointBody.innerHTML = '<tr><td colspan="5">Tidak ada waypoint.</td></tr>';
    segmentBody.innerHTML = '<tr><td colspan="5">Tidak ada segmen trajectory.</td></tr>';
    return;
  }

  const s = trajectory.summary;
  const k = planResult.kinematics;

  kpiLength.textContent = `${s.totalDistanceCm.toFixed(1)} cm`;
  kpiTime.textContent = `${s.totalTimeSec.toFixed(2)} s`;
  kpiMaxVel.textContent = `${s.maxLinearVelCmS.toFixed(1)} cm/s`;
  kpiMaxAcc.textContent = `${s.maxLinearAccCmS2.toFixed(0)} cm/s²`;
  kpiTurns.textContent = `${s.turnCount}${planResult.initialTurnDeg ? ' (+1 awal)' : ''}`;
  kpiRotation.textContent = `${s.totalRotationDeg}°`;

  kinematicsBody.innerHTML = `
    <tr>
      <th>Gerak Lurus (v = ${k.straight.vLinear} cm/s)</th>
      <td>ω = ${k.straight.wRadPerSec.toFixed(2)} rad/s (${k.straight.rpm.toFixed(1)} RPM)</td>
    </tr>
    <tr>
      <th>Pivot Turn di Tempat (v = 0)</th>
      <td>ωR = +${k.pivot.wR.toFixed(2)}, ωL = ${k.pivot.wL.toFixed(2)} rad/s</td>
    </tr>
    <tr>
      <th>Referensi Arc Turn <span class="tag-assumption">ref</span></th>
      <td>ωR = ${k.arc.wR.toFixed(2)}, ωL = ${k.arc.wL.toFixed(2)} rad/s (R ${k.arc.turnRadiusCm.toFixed(1)} cm)</td>
    </tr>
    <tr>
      <th>Resolusi Encoder</th>
      <td>${k.encoder.cmPerTick.toFixed(3)} cm/tick (${params.ppr} PPR)</td>
    </tr>
  `;

  waypointBody.innerHTML = planResult.waypointDetails
    .map((wp) => {
      const dist = wp.index === 'S' ? '—' : `${wp.segmentDistCm.toFixed(0)} cm`;
      const turn = wp.index === 'S'
        ? 'Mulai'
        : `${wp.turnDirection} (${wp.turnAngleDeg}°)`;
      return `<tr>
        <td class="mono">${wp.index}</td>
        <td class="mono">(${wp.x.toFixed(0)}, ${wp.y.toFixed(0)})</td>
        <td>${wp.headingName} (${wp.headingDeg}°)</td>
        <td class="mono">${dist}</td>
        <td>${turn}</td>
      </tr>`;
    })
    .join('');

  if (trajectory.segments.length === 0) {
    segmentBody.innerHTML = '<tr><td colspan="5">Start sama dengan Goal (0 segmen gerak).</td></tr>';
  } else {
    segmentBody.innerHTML = trajectory.segments
      .map((seg) => {
        const mag = seg.mode === 'straight'
          ? `${seg.distanceCm.toFixed(0)} cm`
          : `${seg.angleDeg}°`;
        return `<tr>
          <td class="mono">${seg.id}</td>
          <td>${seg.modeLabel}</td>
          <td>${seg.profileLabel}</td>
          <td class="mono">${mag}</td>
          <td class="mono">${seg.peakValue.toFixed(1)} ${seg.peakUnit} / ${seg.duration.toFixed(2)}s</td>
        </tr>`;
      })
      .join('');
  }
}

export function renderLogSummary(container, parsedLog, logMetrics) {
  if (!parsedLog || (parsedLog.validLines === 0 && parsedLog.ignoredLines === 0)) {
    container.textContent = 'Belum ada data log Serial yang dimasukkan.';
    return;
  }

  const lines = [
    `Titik valid: ${parsedLog.validLines} | Baris diabaikan: ${parsedLog.ignoredLines}`
  ];

  if (logMetrics) {
    lines.push(`Jarak lintasan aktual: ${logMetrics.actualLengthCm.toFixed(1)} cm`);
    if (logMetrics.rmseCm !== null) {
      lines.push(
        `Cross-track RMSE: ${logMetrics.rmseCm.toFixed(2)} cm (maks ${logMetrics.maxCteCm.toFixed(2)} cm)`
      );
    }
    if (logMetrics.goalErrorCm !== null) {
      lines.push(`Galat akhir ke Goal: ${logMetrics.goalErrorCm.toFixed(2)} cm`);
    }
  }

  container.textContent = lines.join(' • ');
}

export function showToast(regionEl, { message, tone = 'info', actionLabel = null, onAction = null, durationMs = 3500 }) {
  regionEl.innerHTML = '';

  const toast = document.createElement('div');
  toast.className = 'toast';
  toast.dataset.tone = tone;

  const text = document.createElement('span');
  text.textContent = message;
  toast.appendChild(text);

  if (actionLabel && typeof onAction === 'function') {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'btn btn-primary';
    btn.textContent = actionLabel;
    btn.addEventListener('click', () => {
      onAction();
      toast.remove();
    });
    toast.appendChild(btn);
  }

  regionEl.appendChild(toast);

  if (durationMs > 0) {
    setTimeout(() => {
      if (toast.isConnected) toast.remove();
    }, durationMs);
  }
}
