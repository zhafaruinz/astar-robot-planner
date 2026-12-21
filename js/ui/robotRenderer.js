/**
 * Dedicated Canvas 2D Renderer for Differential Drive Robot Simulation (Phase 3).
 * Renders:
 * - Simulated trajectory trail
 * - Oriented rectangular robot chassis (rl x rw)
 * - Independent left and right wheels spaced by wheel separation L
 * - Front direction indicator & heading vector
 * - Collision location marker when collision occurs
 */

export function drawSimulatedRobotLayer(ctx, { simState, params, toPxX, toPxY, scale }) {
  if (!simState || !params) return;

  // 1. Simulated trajectory trail
  const trail = simState.trail;
  if (trail && trail.length >= 2) {
    ctx.save();
    ctx.strokeStyle = '#a8db59';
    ctx.lineWidth = 2.25;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.setLineDash([5, 3]);
    ctx.beginPath();
    for (let i = 0; i < trail.length; i++) {
      const px = toPxX(trail[i].x);
      const py = toPxY(trail[i].y);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  }

  // 2. Oriented rectangular differential-drive robot body
  const rx = toPxX(simState.x);
  const ry = toPxY(simState.y);
  const lenPx = params.rl * scale;
  const widPx = params.rw * scale;
  const wheelSepPx = params.LL * scale;
  const wheelDiaPx = Math.max(8, params.rr * 2 * scale);
  const wheelThickPx = Math.max(3.5, Math.min(7, widPx * 0.14));

  const isCollision = simState.status === 'collision';
  const isGoal = simState.status === 'goal_reached';
  const bodyStroke = isCollision ? '#e05a5a' : (isGoal ? '#4ec47d' : '#a8db59');
  const bodyFill = isCollision
    ? 'rgba(224, 90, 90, 0.24)'
    : 'rgba(24, 25, 24, 0.92)';

  ctx.save();
  ctx.translate(rx, ry);
  // Arena Y is up, Canvas Y is down -> rotate by -thetaRad
  ctx.rotate(-simState.thetaRad);

  // Left and Right wheels positioned at +/- (L/2) along lateral Y axis
  const halfSep = wheelSepPx / 2;
  ctx.fillStyle = '#141514';
  ctx.strokeStyle = '#a6a8a2';
  ctx.lineWidth = 1.25;

  // Left wheel (-Y in rotated canvas coords corresponds to +Y lateral in arena)
  ctx.fillRect(-wheelDiaPx / 2, -halfSep - wheelThickPx / 2, wheelDiaPx, wheelThickPx);
  ctx.strokeRect(-wheelDiaPx / 2, -halfSep - wheelThickPx / 2, wheelDiaPx, wheelThickPx);

  // Right wheel (+Y in rotated canvas coords corresponds to -Y lateral in arena)
  ctx.fillRect(-wheelDiaPx / 2, halfSep - wheelThickPx / 2, wheelDiaPx, wheelThickPx);
  ctx.strokeRect(-wheelDiaPx / 2, halfSep - wheelThickPx / 2, wheelDiaPx, wheelThickPx);

  // Rectangular robot chassis (X = forward length rl, Y = lateral width rw)
  ctx.fillStyle = bodyFill;
  ctx.strokeStyle = bodyStroke;
  ctx.lineWidth = 1.75;
  ctx.beginPath();
  ctx.roundRect(-lenPx / 2, -widPx / 2, lenPx, widPx, 3);
  ctx.fill();
  ctx.stroke();

  // Front direction stripe & chevron indicator (+X is forward)
  const noseX = lenPx / 2;
  ctx.fillStyle = bodyStroke;
  ctx.beginPath();
  ctx.moveTo(noseX - 1, 0);
  ctx.lineTo(noseX - Math.max(6, lenPx * 0.24), -Math.max(4, widPx * 0.22));
  ctx.lineTo(noseX - Math.max(6, lenPx * 0.24), Math.max(4, widPx * 0.22));
  ctx.closePath();
  ctx.fill();

  // Center axle dot
  ctx.fillStyle = '#e6edf3';
  ctx.beginPath();
  ctx.arc(0, 0, 2.2, 0, Math.PI * 2);
  ctx.fill();

  // Heading vector extending ahead of nose
  ctx.strokeStyle = bodyStroke;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(noseX, 0);
  ctx.lineTo(noseX + Math.max(10, lenPx * 0.35), 0);
  ctx.stroke();

  ctx.restore();

  // 3. Collision marker (exact point of wall or boundary contact)
  if (isCollision && simState.collision && simState.collision.location) {
    const cx = toPxX(simState.collision.location.x);
    const cy = toPxY(simState.collision.location.y);

    ctx.save();
    ctx.strokeStyle = '#ef4444';
    ctx.fillStyle = 'rgba(239, 68, 68, 0.25)';
    ctx.lineWidth = 2;

    ctx.beginPath();
    ctx.arc(cx, cy, 10, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(cx - 5, cy - 5);
    ctx.lineTo(cx + 5, cy + 5);
    ctx.moveTo(cx + 5, cy - 5);
    ctx.lineTo(cx - 5, cy + 5);
    ctx.stroke();
    ctx.restore();
  }
}
