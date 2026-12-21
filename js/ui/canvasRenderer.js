import { ARENA_CM } from '../core/constants.js';
import { drawSimulatedRobotLayer } from './robotRenderer.js';

const RULER_TICKS = [0, 20, 40, 60, 80, 100, 122];
const PAD = { top: 10, right: 12, bottom: 24, left: 34 };

export class ArenaCanvasRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.metrics = {
      width: 600,
      height: 600,
      dpr: 1,
      originX: PAD.left,
      originY: PAD.top,
      arenaPx: 500
    };
    this.latestState = null;

    this.resizeObserver = new ResizeObserver(() => {
      this.resize();
      if (this.latestState) {
        this.render(this.latestState);
      }
    });
    this.resizeObserver.observe(canvas);
    this.resize();
  }

  resize() {
    const rect = this.canvas.getBoundingClientRect();
    const cssW = Math.max(240, Math.floor(rect.width));
    const cssH = Math.max(240, Math.floor(rect.height));
    const dpr = Math.min(window.devicePixelRatio || 1, 2.5);

    this.canvas.width = Math.round(cssW * dpr);
    this.canvas.height = Math.round(cssH * dpr);

    const availW = cssW - PAD.left - PAD.right;
    const availH = cssH - PAD.top - PAD.bottom;
    const arenaPx = Math.max(120, Math.floor(Math.min(availW, availH)));
    const originX = Math.floor(PAD.left + (availW - arenaPx) / 2);
    const originY = Math.floor(PAD.top + (availH - arenaPx) / 2);

    this.metrics = {
      width: cssW,
      height: cssH,
      dpr,
      originX,
      originY,
      arenaPx
    };
  }

  screenToArena(clientX, clientY) {
    const rect = this.canvas.getBoundingClientRect();
    const { originX, originY, arenaPx } = this.metrics;
    const localX = clientX - rect.left - originX;
    const localY = clientY - rect.top - originY;
    const scale = ARENA_CM / arenaPx;

    return {
      x: localX * scale,
      y: ARENA_CM - localY * scale,
      inBounds: localX >= 0 && localX <= arenaPx && localY >= 0 && localY <= arenaPx
    };
  }

  render(state) {
    this.latestState = state;
    const { ctx, metrics } = this;
    const { width, height, dpr, originX, originY, arenaPx } = metrics;
    const s = arenaPx / ARENA_CM;
    const toPxX = (xCm) => originX + xCm * s;
    const toPxY = (yCm) => originY + (ARENA_CM - yCm) * s;

    ctx.save();
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Outer frame background (Warm Carbon Studio)
    ctx.fillStyle = '#181918';
    ctx.fillRect(0, 0, width, height);

    // Arena canvas ground
    ctx.fillStyle = '#141514';
    ctx.fillRect(originX, originY, arenaPx, arenaPx);

    // Clip all arena-space layers strictly to 122x122 cm bounds (fixes 4 cm 31*4=124cm bleed)
    ctx.save();
    ctx.beginPath();
    ctx.rect(originX, originY, arenaPx, arenaPx);
    ctx.clip();

    this.#drawGridLines(ctx, originX, originY, arenaPx, s, state.cell, state.N);
    this.#drawCells(ctx, state, toPxX, s);
    this.#drawSearchVisualization(ctx, state, toPxX, s);
    if (!state.searchViz || !state.searchViz.active || state.searchViz.isComplete) {
      this.#drawPlannedPath(ctx, state.planResult, toPxX, toPxY);
    }
    this.#drawActualTrace(ctx, state.actualPoints, toPxX, toPxY);
    this.#drawRobotStart(ctx, state, toPxX, toPxY, s);
    this.#drawGoalMarker(ctx, state.goal, toPxX, toPxY);
    if (state.simState) {
      drawSimulatedRobotLayer(ctx, {
        simState: state.simState,
        params: state.params,
        toPxX,
        toPxY,
        scale: s
      });
      if (state.simUltrasonic) {
        this.#drawUltrasonicRays(ctx, state.simUltrasonic, toPxX, toPxY);
      }
    }
    if (state.liveHardwarePose) {
      this.#drawLiveHardwareMarker(ctx, state.liveHardwarePose, state.params, toPxX, toPxY);
    }
    if (state.localizedPose && state.liveHardwarePose && state.localizedPose.shiftCm >= 0.5) {
      this.#drawLocalizedGhostMarker(ctx, state.liveHardwarePose, state.localizedPose, toPxX, toPxY);
    }
    this.#drawCursorCell(ctx, state.hoverCell, state.cell, toPxX, s);

    ctx.restore();

    // Arena boundary border
    ctx.strokeStyle = '#333633';
    ctx.lineWidth = 1;
    ctx.strokeRect(originX + 0.5, originY + 0.5, arenaPx - 1, arenaPx - 1);

    // Precision cm rulers
    this.#drawRulers(ctx, originX, originY, arenaPx, toPxX, toPxY);

    ctx.restore();
  }

  #drawGridLines(ctx, originX, originY, arenaPx, s, cell, N) {
    // Minor 10 cm drafting grid (Warm Carbon)
    ctx.strokeStyle = '#1d1f1d';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let cm = 10; cm < ARENA_CM; cm += 10) {
      if (cm % 20 === 0) continue;
      const x = Math.round(originX + cm * s) + 0.5;
      const y = Math.round(originY + (ARENA_CM - cm) * s) + 0.5;
      ctx.moveTo(x, originY);
      ctx.lineTo(x, originY + arenaPx);
      ctx.moveTo(originX, y);
      ctx.lineTo(originX + arenaPx, y);
    }
    ctx.stroke();

    // Major 20 cm drafting grid
    ctx.strokeStyle = '#272a27';
    ctx.beginPath();
    for (let cm = 20; cm < ARENA_CM; cm += 20) {
      const x = Math.round(originX + cm * s) + 0.5;
      const y = Math.round(originY + (ARENA_CM - cm) * s) + 0.5;
      ctx.moveTo(x, originY);
      ctx.lineTo(x, originY + arenaPx);
      ctx.moveTo(originX, y);
      ctx.lineTo(originX + arenaPx, y);
    }
    ctx.stroke();

    // Show cell subdivisions explicitly when resolution is 4 cm
    if (cell >= 4) {
      ctx.strokeStyle = 'rgba(36, 48, 65, 0.45)';
      ctx.beginPath();
      for (let i = 1; i < N; i++) {
        const cm = i * cell;
        const x = Math.round(originX + cm * s) + 0.5;
        const y = Math.round(originY + (ARENA_CM - cm) * s) + 0.5;
        ctx.moveTo(x, originY);
        ctx.lineTo(x, originY + arenaPx);
        ctx.moveTo(originX, y);
        ctx.lineTo(originX + arenaPx, y);
      }
      ctx.stroke();
    }
  }

  #drawCells(ctx, state, toPxX, s) {
    const { N, cell, wall, blocked, showSafety, originYOffset } = {
      ...state,
      originYOffset: 0
    };
    void originYOffset;
    const { originY } = this.metrics;
    const cellPx = cell * s;

    if (showSafety && blocked) {
      ctx.fillStyle = 'rgba(224, 90, 90, 0.14)';
      for (let j = 0; j < N; j++) {
        const y = originY + (ARENA_CM - (j + 1) * cell) * s;
        for (let i = 0; i < N; i++) {
          const idx = j * N + i;
          if (!wall[idx] && blocked[idx]) {
            ctx.fillRect(toPxX(i * cell), y, cellPx + 0.4, cellPx + 0.4);
          }
        }
      }
    }

    // Physical walls (Warm Stone Graphite)
    ctx.fillStyle = '#5c615d';
    ctx.strokeStyle = '#7e847f';
    ctx.lineWidth = 0.75;
    for (let j = 0; j < N; j++) {
      const y = originY + (ARENA_CM - (j + 1) * cell) * s;
      for (let i = 0; i < N; i++) {
        if (wall[j * N + i]) {
          const x = toPxX(i * cell);
          ctx.fillRect(x, y, cellPx + 0.4, cellPx + 0.4);
          if (cellPx >= 6) {
            ctx.strokeRect(x + 0.4, y + 0.4, cellPx - 0.8, cellPx - 0.8);
          }
        }
      }
    }
  }

  #drawSearchVisualization(ctx, state, toPxX, s) {
    const viz = state.searchViz;
    if (!viz || !viz.active) return;

    const { cell } = state;
    const { originY } = this.metrics;
    const cellPx = cell * s;

    // Closed set (expanded nodes)
    if (viz.closedCells && viz.closedCells.size > 0) {
      ctx.fillStyle = 'rgba(148, 163, 184, 0.22)';
      for (const node of viz.closedCells.values()) {
        const x = toPxX(node.x * cell);
        const y = originY + (ARENA_CM - (node.y + 1) * cell) * s;
        ctx.fillRect(x, y, cellPx + 0.3, cellPx + 0.3);
      }
    }

    // Open set (frontier nodes)
    if (viz.openCells && viz.openCells.size > 0) {
      ctx.fillStyle = 'rgba(56, 189, 248, 0.28)';
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.65)';
      ctx.lineWidth = 0.75;
      for (const node of viz.openCells.values()) {
        const x = toPxX(node.x * cell);
        const y = originY + (ARENA_CM - (node.y + 1) * cell) * s;
        ctx.fillRect(x, y, cellPx + 0.3, cellPx + 0.3);
        if (cellPx >= 5) {
          ctx.strokeRect(x + 0.4, y + 0.4, cellPx - 0.8, cellPx - 0.8);
        }
      }
    }

    // Currently expanding node
    if (viz.activeNode) {
      const node = viz.activeNode;
      const x = toPxX(node.x * cell);
      const y = originY + (ARENA_CM - (node.y + 1) * cell) * s;
      ctx.fillStyle = 'rgba(245, 158, 11, 0.55)';
      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 1.5;
      ctx.fillRect(x, y, cellPx, cellPx);
      ctx.strokeRect(x + 0.5, y + 0.5, Math.max(2, cellPx - 1), Math.max(2, cellPx - 1));
    }
  }

  #drawPlannedPath(ctx, planResult, toPxX, toPxY) {
    if (!planResult || !planResult.wp || planResult.wp.length === 0) return;
    const { wp } = planResult;

    if (wp.length >= 2) {
      ctx.strokeStyle = '#56c4d8';
      ctx.lineWidth = 2.75;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();
      wp.forEach((p, idx) => {
        const x = toPxX(p[0]);
        const y = toPxY(p[1]);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();

      // Segment direction arrows
      ctx.fillStyle = '#56c4d8';
      for (let i = 0; i < wp.length - 1; i++) {
        const x1 = toPxX(wp[i][0]);
        const y1 = toPxY(wp[i][1]);
        const x2 = toPxX(wp[i + 1][0]);
        const y2 = toPxY(wp[i + 1][1]);
        if (Math.hypot(x2 - x1, y2 - y1) < 28) continue;
        const mx = (x1 + x2) / 2;
        const my = (y1 + y2) / 2;
        const ang = Math.atan2(y2 - y1, x2 - x1);
        ctx.save();
        ctx.translate(mx, my);
        ctx.rotate(ang);
        ctx.beginPath();
        ctx.moveTo(5, 0);
        ctx.lineTo(-4, -3.5);
        ctx.lineTo(-4, 3.5);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
      }
    }

    // Waypoint nodes
    for (let i = 1; i < wp.length; i++) {
      const x = toPxX(wp[i][0]);
      const y = toPxY(wp[i][1]);
      ctx.fillStyle = '#e5a93c';
      ctx.strokeStyle = '#141514';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(x, y, 4.2, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    }
  }

  #drawActualTrace(ctx, actualPoints, toPxX, toPxY) {
    if (!actualPoints || actualPoints.length === 0) return;

    if (actualPoints.length >= 2) {
      ctx.strokeStyle = '#e879f9';
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.beginPath();
      actualPoints.forEach((p, idx) => {
        const x = toPxX(p[0]);
        const y = toPxY(p[1]);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    ctx.fillStyle = '#e879f9';
    for (const p of actualPoints) {
      ctx.beginPath();
      ctx.arc(toPxX(p[0]), toPxY(p[1]), 2.2, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  #drawLiveHardwareMarker(ctx, pose, params, toPxX, toPxY) {
    if (!pose || !Number.isFinite(pose.xCm) || !Number.isFinite(pose.yCm)) return;
    const x = toPxX(pose.xCm);
    const y = toPxY(pose.yCm);
    const yawWorldDeg = Number(pose.yawDeg) || 0;
    const yawWorldRad = yawWorldDeg * (Math.PI / 180);
    const yawRad = -yawWorldRad;

    // Real-time 3-ray ultrasonic hitscan from LIVE hardware nose (left/front/right)
    const halfLen = (params?.rl || 14) * 0.5;
    const oxWorld = pose.xCm + Math.cos(yawWorldRad) * halfLen;
    const oyWorld = pose.yCm + Math.sin(yawWorldRad) * halfLen;
    const ox = toPxX(oxWorld);
    const oy = toPxY(oyWorld);
    const rays = [
      { tag: 'L', distCm: pose.leftCm, offsetDeg: Number.isFinite(pose.leftDeg) ? pose.leftDeg : 40 },
      { tag: 'F', distCm: pose.frontCm, offsetDeg: 0 },
      { tag: 'R', distCm: pose.rightCm, offsetDeg: Number.isFinite(pose.rightDeg) ? pose.rightDeg : -40 }
    ];

    ctx.save();
    ctx.font = '600 9px "JetBrains Mono", monospace';
    ctx.textBaseline = 'middle';
    for (const r of rays) {
      if (!Number.isFinite(r.distCm) || r.distCm <= 0 || r.distCm >= 400) continue;
      const d = Math.min(r.distCm, 120);
      const ang = (yawWorldDeg + r.offsetDeg) * (Math.PI / 180);
      const hx = toPxX(oxWorld + Math.cos(ang) * d);
      const hy = toPxY(oyWorld + Math.sin(ang) * d);
      const close = r.distCm < 15;
      const color = close ? '#e5a93c' : '#e879f9';

      ctx.strokeStyle = close ? 'rgba(229, 169, 60, 0.9)' : 'rgba(232, 121, 249, 0.72)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(hx, hy);
      ctx.stroke();

      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(hx, hy, 3, 0, Math.PI * 2);
      ctx.fill();

      const label = `${r.tag}:${Math.round(r.distCm)}`;
      const tx = ox + (hx - ox) * 0.78;
      const ty = oy + (hy - oy) * 0.78;
      ctx.textAlign = 'center';
      ctx.fillStyle = 'rgba(18, 20, 18, 0.8)';
      const tw = ctx.measureText(label).width + 4;
      ctx.fillRect(tx - tw / 2, ty - 6, tw, 12);
      ctx.fillStyle = close ? '#fde68a' : '#f5d0fe';
      ctx.fillText(label, tx, ty);
    }
    ctx.restore();

    ctx.save();
    ctx.translate(x, y);

    // Outer GPS-style halo ring
    ctx.beginPath();
    ctx.arc(0, 0, 12, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(232, 121, 249, 0.22)';
    ctx.fill();
    ctx.lineWidth = 1.6;
    ctx.strokeStyle = '#e879f9';
    ctx.stroke();

    // Directional heading arrow
    ctx.save();
    ctx.rotate(yawRad);
    ctx.beginPath();
    ctx.moveTo(9, 0);
    ctx.lineTo(-5, -5.5);
    ctx.lineTo(-2.5, 0);
    ctx.lineTo(-5, 5.5);
    ctx.closePath();
    ctx.fillStyle = '#f5d0fe';
    ctx.fill();
    ctx.lineWidth = 1;
    ctx.strokeStyle = '#701a75';
    ctx.stroke();
    ctx.restore();

    // Compact LIVE tag
    ctx.font = '600 9px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'bottom';
    ctx.fillStyle = '#f5d0fe';
    ctx.fillText('LIVE', 0, -14);
    ctx.restore();
  }

  #drawLocalizedGhostMarker(ctx, livePose, estPose, toPxX, toPxY) {
    const lx = toPxX(livePose.xCm);
    const ly = toPxY(livePose.yCm);
    const ex = toPxX(estPose.xCm);
    const ey = toPxY(estPose.yCm);

    ctx.save();
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.78)';
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.moveTo(lx, ly);
    ctx.lineTo(ex, ey);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(ex, ey, 9, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(56, 189, 248, 0.14)';
    ctx.fill();
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 1.5;
    ctx.stroke();

    ctx.setLineDash([]);
    ctx.font = '600 9px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    ctx.fillStyle = '#bae6fd';
    ctx.fillText('EST', ex, ey + 11);
    ctx.restore();
  }

  #drawRobotStart(ctx, state, toPxX, toPxY, s) {
    const { start, startHeading, params } = state;
    const sx = toPxX(start.x);
    const sy = toPxY(start.y);
    const bodyRadiusPx = (Math.hypot(params.rw, params.rl) / 2) * s;

    // Robot circumradius footprint
    ctx.save();
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(sx, sy, bodyRadiusPx, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();

    // Start core dot
    ctx.fillStyle = '#22c55e';
    ctx.strokeStyle = '#0b0f14';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(sx, sy, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    // Heading vector arrow (0=East, 1=North, 2=West, 3=South)
    const canvasAngles = [0, -Math.PI / 2, Math.PI, Math.PI / 2];
    const ang = canvasAngles[startHeading] ?? 0;
    const tipDist = Math.max(14, bodyRadiusPx * 0.85);
    const tx = sx + Math.cos(ang) * tipDist;
    const ty = sy + Math.sin(ang) * tipDist;

    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(tx, ty);
    ctx.stroke();

    ctx.save();
    ctx.translate(tx, ty);
    ctx.rotate(ang);
    ctx.fillStyle = '#22c55e';
    ctx.beginPath();
    ctx.moveTo(4, 0);
    ctx.lineTo(-3, -3);
    ctx.lineTo(-3, 3);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  #drawGoalMarker(ctx, goal, toPxX, toPxY) {
    const gx = toPxX(goal.x);
    const gy = toPxY(goal.y);

    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.75;
    ctx.beginPath();
    ctx.arc(gx, gy, 8, 0, Math.PI * 2);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(gx - 11, gy);
    ctx.lineTo(gx + 11, gy);
    ctx.moveTo(gx, gy - 11);
    ctx.lineTo(gx, gy + 11);
    ctx.stroke();

    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.arc(gx, gy, 3.5, 0, Math.PI * 2);
    ctx.fill();
  }

  #drawUltrasonicRays(ctx, us, toPxX, toPxY) {
    const ox = toPxX(us.originX);
    const oy = toPxY(us.originY);
    const rays = [
      { tag: 'L', r: us.left },
      { tag: 'F', r: us.front },
      { tag: 'R', r: us.right }
    ];

    ctx.save();
    ctx.font = '600 9px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.lineWidth = 1.25;
    for (const item of rays) {
      const r = item.r;
      if (!r) continue;
      const hx = toPxX(r.hitX);
      const hy = toPxY(r.hitY);
      const close = r.distCm < 15;
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = close ? 'rgba(229, 169, 60, 0.8)' : 'rgba(143, 166, 142, 0.55)';
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(hx, hy);
      ctx.stroke();

      ctx.setLineDash([]);
      ctx.fillStyle = close ? '#e5a93c' : '#8fa68e';
      ctx.beginPath();
      ctx.arc(hx, hy, 2.5, 0, Math.PI * 2);
      ctx.fill();

      if (Number.isFinite(r.distCm) && r.distCm > 0) {
        const label = `~${item.tag}:${Math.round(r.distCm)}`;
        const tx = ox + (hx - ox) * 0.52;
        const ty = oy + (hy - oy) * 0.52;
        const tw = ctx.measureText(label).width + 4;
        ctx.fillStyle = 'rgba(18, 20, 18, 0.78)';
        ctx.fillRect(tx - tw / 2, ty - 6, tw, 12);
        ctx.fillStyle = close ? '#fde68a' : '#c9d8c8';
        ctx.fillText(label, tx, ty);
      }
    }
    ctx.restore();
  }

  #drawCursorCell(ctx, hoverCell, cell, toPxX, s) {
    if (!hoverCell) return;
    const { originY } = this.metrics;
    const cellPx = cell * s;
    const x = toPxX(hoverCell.i * cell);
    const y = originY + (ARENA_CM - (hoverCell.j + 1) * cell) * s;

    ctx.strokeStyle = 'rgba(143, 166, 142, 0.9)';
    ctx.lineWidth = 1.25;
    ctx.strokeRect(x + 0.5, y + 0.5, Math.max(2, cellPx - 1), Math.max(2, cellPx - 1));
  }

  #drawRulers(ctx, originX, originY, arenaPx, toPxX, toPxY) {
    ctx.fillStyle = '#8e918b';
    ctx.strokeStyle = '#333633';
    ctx.font = '11px "JetBrains Mono", ui-monospace, monospace';
    ctx.lineWidth = 1;

    // X-axis bottom ticks
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (const cm of RULER_TICKS) {
      const x = Math.round(toPxX(cm)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(x, originY + arenaPx);
      ctx.lineTo(x, originY + arenaPx + 4);
      ctx.stroke();
      ctx.fillText(String(cm), x, originY + arenaPx + 6);
    }

    // Y-axis left ticks
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const cm of RULER_TICKS) {
      const y = Math.round(toPxY(cm)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(originX - 4, y);
      ctx.lineTo(originX, y);
      ctx.stroke();
      ctx.fillText(String(cm), originX - 6, y);
    }
  }
}
