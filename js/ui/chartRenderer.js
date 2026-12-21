export const CHART_DEFINITIONS = [
  {
    id: 'chart-pos-x',
    title: 'Position X vs Time',
    unit: 'cm',
    series: [{ key: 'x', label: 'X', color: '#56c4d8' }]
  },
  {
    id: 'chart-pos-y',
    title: 'Position Y vs Time',
    unit: 'cm',
    series: [{ key: 'y', label: 'Y', color: '#8fa68e' }]
  },
  {
    id: 'chart-lin-vel',
    title: 'Linear Velocity vs Time',
    unit: 'cm/s',
    series: [{ key: 'v', label: 'v(t)', color: '#4ec47d' }]
  },
  {
    id: 'chart-ang-vel',
    title: 'Angular Velocity vs Time',
    unit: '°/s',
    series: [{ key: 'wDeg', label: 'ω(t)', color: '#e5a93c' }]
  },
  {
    id: 'chart-accel',
    title: 'Linear Acceleration vs Time',
    unit: 'cm/s²',
    series: [
      { key: 'a', label: 'a(t)', color: '#e05a5a' }
    ]
  },
  {
    id: 'chart-wheels',
    title: 'Wheel Angular Velocity (ωL & ωR)',
    unit: 'rad/s',
    series: [
      { key: 'wR', label: 'ωR', color: '#56c4d8' },
      { key: 'wL', label: 'ωL', color: '#d682e8' }
    ]
  }
];

const PAD = { top: 10, right: 10, bottom: 22, left: 42 };

function formatAxisTick(val) {
  const abs = Math.abs(val);
  if (abs >= 100) return val.toFixed(0);
  if (abs >= 10) return val.toFixed(1);
  return val.toFixed(2).replace(/\.00$/, '');
}

export class EngineeringChartSuite {
  constructor(containerEl) {
    this.containerEl = containerEl;
    this.charts = new Map();
    this.latestTrajectory = null;
    this.hoverTime = null;

    this.#mount();
  }

  #mount() {
    this.containerEl.innerHTML = '';

    for (const def of CHART_DEFINITIONS) {
      const block = document.createElement('div');
      block.className = 'chart-block';

      const header = document.createElement('div');
      header.className = 'chart-header';

      const titleWrap = document.createElement('div');
      titleWrap.className = 'chart-title-wrap';

      const title = document.createElement('span');
      title.className = 'chart-title';
      title.textContent = def.title;
      titleWrap.appendChild(title);

      if (def.series.length > 1) {
        const legend = document.createElement('span');
        legend.className = 'chart-inline-legend';
        for (const s of def.series) {
          const item = document.createElement('span');
          item.className = 'chart-legend-tag';
          item.innerHTML = `<span class="swatch" style="background:${s.color}"></span>${s.label}`;
          legend.appendChild(item);
        }
        titleWrap.appendChild(legend);
      }

      const readout = document.createElement('span');
      readout.className = 'chart-readout mono';
      readout.textContent = def.unit;

      header.append(titleWrap, readout);

      const canvas = document.createElement('canvas');
      canvas.id = def.id;
      canvas.className = 'chart-canvas';
      canvas.setAttribute('role', 'img');
      canvas.setAttribute('aria-label', `${def.title} (${def.unit})`);

      block.append(header, canvas);
      this.containerEl.appendChild(block);

      const entry = {
        def,
        canvas,
        ctx: canvas.getContext('2d'),
        readout,
        width: 480,
        height: 176
      };

      canvas.addEventListener('pointermove', (e) => {
        if (!this.latestTrajectory || this.latestTrajectory.samples.length < 2) return;
        const rect = canvas.getBoundingClientRect();
        const plotW = Math.max(1, rect.width - PAD.left - PAD.right);
        const relX = (e.clientX - rect.left - PAD.left) / plotW;
        const totalT = this.latestTrajectory.summary.totalTimeSec;
        if (relX >= 0 && relX <= 1 && totalT > 0) {
          this.hoverTime = relX * totalT;
          this.renderAll(this.latestTrajectory);
        }
      });

      canvas.addEventListener('pointerleave', () => {
        if (this.hoverTime !== null) {
          this.hoverTime = null;
          this.renderAll(this.latestTrajectory);
        }
      });

      this.charts.set(def.id, entry);
    }

    this.resizeObserver = new ResizeObserver(() => {
      if (this.latestTrajectory !== undefined) {
        this.renderAll(this.latestTrajectory);
      }
    });
    this.resizeObserver.observe(this.containerEl);
  }

  renderAll(trajectory) {
    this.latestTrajectory = trajectory;
    for (const entry of this.charts.values()) {
      this.#renderSingle(entry, trajectory);
    }
  }

  #findSampleAtTime(samples, t) {
    let lo = 0;
    let hi = samples.length - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (samples[mid].t < t) lo = mid + 1;
      else hi = mid;
    }
    if (lo > 0 && Math.abs(samples[lo - 1].t - t) < Math.abs(samples[lo].t - t)) {
      return samples[lo - 1];
    }
    return samples[lo];
  }

  #renderSingle(entry, trajectory) {
    const { def, canvas, ctx, readout } = entry;
    const rect = canvas.getBoundingClientRect();
    const cssW = Math.max(240, Math.floor(rect.width || 480));
    const cssH = Math.max(140, Math.floor(rect.height || 176));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);

    if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
      canvas.width = Math.round(cssW * dpr);
      canvas.height = Math.round(cssH * dpr);
    }

    ctx.save();
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Background (Warm Carbon Plot Ground)
    ctx.fillStyle = '#141514';
    ctx.fillRect(0, 0, cssW, cssH);

    const plotX = PAD.left;
    const plotY = PAD.top;
    const plotW = Math.max(40, cssW - PAD.left - PAD.right);
    const plotH = Math.max(40, cssH - PAD.top - PAD.bottom);

    if (!trajectory || !trajectory.samples || trajectory.samples.length < 2 || trajectory.summary.totalTimeSec <= 0) {
      ctx.strokeStyle = '#282b28';
      ctx.strokeRect(plotX + 0.5, plotY + 0.5, plotW - 1, plotH - 1);
      ctx.fillStyle = '#82857f';
      ctx.font = '12px "JetBrains Mono", ui-monospace, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('Tidak ada profil gerak aktif', plotX + plotW / 2, plotY + plotH / 2);
      readout.textContent = def.unit;
      ctx.restore();
      return;
    }

    const samples = trajectory.samples;
    const totalT = trajectory.summary.totalTimeSec;

    // Compute Y bounds across all series in this chart
    let minY = Infinity;
    let maxY = -Infinity;
    for (const s of def.series) {
      for (let i = 0; i < samples.length; i++) {
        const v = samples[i][s.key];
        if (v < minY) minY = v;
        if (v > maxY) maxY = v;
      }
    }

    if (!Number.isFinite(minY) || !Number.isFinite(maxY)) {
      minY = 0;
      maxY = 1;
    }
    if (Math.abs(maxY - minY) < 1e-6) {
      const pad = Math.max(1, Math.abs(maxY) * 0.2);
      minY -= pad;
      maxY += pad;
    } else {
      const margin = (maxY - minY) * 0.1;
      minY -= margin;
      maxY += margin;
    }

    const toX = (t) => plotX + (t / totalT) * plotW;
    const toY = (v) => plotY + (1 - (v - minY) / (maxY - minY)) * plotH;

    // Horizontal grid & Y labels
    ctx.font = '11px "JetBrains Mono", ui-monospace, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    const yTicks = 3;
    for (let i = 0; i <= yTicks; i++) {
      const frac = i / yTicks;
      const val = minY + frac * (maxY - minY);
      const y = Math.round(toY(val)) + 0.5;
      ctx.strokeStyle = '#222422';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(plotX, y);
      ctx.lineTo(plotX + plotW, y);
      ctx.stroke();

      ctx.fillStyle = '#8e918b';
      ctx.fillText(formatAxisTick(val), plotX - 6, y);
    }

    // Zero reference line if visible
    if (minY < 0 && maxY > 0) {
      const y0 = Math.round(toY(0)) + 0.5;
      ctx.strokeStyle = '#383c38';
      ctx.beginPath();
      ctx.moveTo(plotX, y0);
      ctx.lineTo(plotX + plotW, y0);
      ctx.stroke();
    }

    // X-axis ticks (start, mid, end)
    ctx.textBaseline = 'top';
    const xTicks = [0, totalT * 0.5, totalT];
    xTicks.forEach((t, idx) => {
      const x = Math.round(toX(t)) + 0.5;
      ctx.strokeStyle = '#222422';
      ctx.beginPath();
      ctx.moveTo(x, plotY);
      ctx.lineTo(x, plotY + plotH);
      ctx.stroke();

      ctx.textAlign = idx === 0 ? 'left' : (idx === xTicks.length - 1 ? 'right' : 'center');
      ctx.fillStyle = '#8e918b';
      ctx.fillText(`${t.toFixed(1)}s`, x, plotY + plotH + 4);
    });

    // Plot border
    ctx.strokeStyle = '#2c2f2c';
    ctx.strokeRect(plotX + 0.5, plotY + 0.5, plotW - 1, plotH - 1);

    // Draw series polylines
    for (const s of def.series) {
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.75;
      ctx.lineJoin = 'round';
      ctx.beginPath();
      for (let i = 0; i < samples.length; i++) {
        const px = toX(samples[i].t);
        const py = toY(samples[i][s.key]);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
    }

    // Hover crosshair + live readout
    if (this.hoverTime !== null) {
      const sample = this.#findSampleAtTime(samples, this.hoverTime);
      const hx = Math.round(toX(sample.t)) + 0.5;
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.45)';
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(hx, plotY);
      ctx.lineTo(hx, plotY + plotH);
      ctx.stroke();
      ctx.setLineDash([]);

      const parts = def.series.map((s) => `${s.label}=${sample[s.key].toFixed(2)}`);
      readout.textContent = `t=${sample.t.toFixed(2)}s • ${parts.join(' ')} ${def.unit}`;

      for (const s of def.series) {
        ctx.fillStyle = s.color;
        ctx.beginPath();
        ctx.arc(hx, toY(sample[s.key]), 3, 0, Math.PI * 2);
        ctx.fill();
      }
    } else {
      const last = samples[samples.length - 1];
      const maxAbs = Math.max(...def.series.map((s) => Math.max(...samples.map((p) => Math.abs(p[s.key])))));
      readout.textContent = `maks ${maxAbs.toFixed(1)} ${def.unit} (akhir ${last[def.series[0].key].toFixed(1)})`;
    }

    ctx.restore();
  }
}
