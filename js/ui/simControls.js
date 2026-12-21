const STATUS_LABELS = {
  idle: 'Siap',
  running: 'Berjalan',
  paused: 'Dijeda',
  goal_reached: 'Goal Tercapai',
  collision: 'Tabrakan Terdeteksi'
};

export function renderSimulationUI(elements, snapshot, canRun) {
  const {
    btnPlay,
    btnPause,
    btnStep,
    btnReset,
    timeReadout,
    progressFill,
    poseBody,
    collisionBox,
    compareBody
  } = elements;

  const sim = snapshot.state;
  const cmp = snapshot.comparison;
  const totalT = snapshot.totalTimeSec || 0;
  const pct = Math.round((sim.progress || 0) * 100);

  // Playback buttons
  btnPlay.disabled = !canRun || sim.status === 'running';
  btnPause.disabled = sim.status !== 'running' && sim.status !== 'paused';
  btnPause.textContent = sim.status === 'paused' ? 'Resume' : 'Pause';
  btnStep.disabled = !canRun || sim.status === 'running' || sim.status === 'goal_reached' || sim.status === 'collision';
  btnReset.disabled = sim.status === 'idle' && sim.t === 0;

  // Compact playback telemetry + progress
  const statusLabel = STATUS_LABELS[sim.status] || sim.status;
  const cleanDeg = Math.abs(sim.thetaDeg) < 0.05 ? 0 : sim.thetaDeg;
  const cleanRad = Math.abs(sim.thetaRad) < 0.0005 ? 0 : sim.thetaRad;
  timeReadout.innerHTML =
    `<strong>${statusLabel}</strong> • t=<strong>${sim.t.toFixed(2)}</strong>/${totalT.toFixed(2)}s ` +
    `(<strong>${pct}%</strong>) • (${sim.x.toFixed(1)}, ${sim.y.toFixed(1)}) cm • θ=<strong>${cleanDeg.toFixed(0)}°</strong>`;

  if (progressFill) {
    progressFill.style.width = `${pct}%`;
    progressFill.dataset.state = sim.status;
  }

  // Collision status box
  if (sim.status === 'collision' && sim.collision) {
    collisionBox.className = 'notice-box is-error';
    collisionBox.querySelector('.notice-text').textContent =
      `${sim.collision.message} Simulasi dihentikan otomatis (jalur A* tidak diubah).`;
  } else if (sim.status === 'goal_reached') {
    collisionBox.className = 'notice-box is-success';
    collisionBox.querySelector('.notice-text').textContent =
      `Robot mencapai Goal tanpa tabrakan pada t = ${sim.t.toFixed(2)} s.`;
  } else {
    collisionBox.className = 'notice-box';
    collisionBox.querySelector('.notice-text').textContent =
      'Collision detection aktif (footprint persegi panjang berorientasi terhadap dinding & batas arena 122×122 cm).';
  }

  // Robot pose & state table
  poseBody.innerHTML = `
    <tr>
      <th>Status Simulasi</th>
      <td>${statusLabel} (${pct}%)</td>
    </tr>
    <tr>
      <th>Posisi (X, Y)</th>
      <td>(${sim.x.toFixed(2)}, ${sim.y.toFixed(2)}) cm</td>
    </tr>
    <tr>
      <th>Heading θ</th>
      <td>${cleanDeg.toFixed(1)}° (${cleanRad.toFixed(3)} rad)</td>
    </tr>
    <tr>
      <th>Kecepatan Linear / Sudut</th>
      <td>v = ${sim.v.toFixed(2)} cm/s | ω = ${sim.omegaDeg.toFixed(1)}°/s</td>
    </tr>
    <tr>
      <th>Kecepatan Roda (ωL, ωR)</th>
      <td>ωL = ${sim.wL.toFixed(2)}, ωR = ${sim.wR.toFixed(2)} rad/s</td>
    </tr>
    <tr>
      <th>Waktu &amp; Timestep</th>
      <td>${sim.t.toFixed(2)} / ${totalT.toFixed(2)} s (dt = ${snapshot.fixedDt} s)</td>
    </tr>
    ${snapshot.ultrasonic ? `
    <tr>
      <th>Ultrasonik Sim (L/F/R)</th>
      <td>${snapshot.ultrasonic.left.distCm.toFixed(1)} / ${snapshot.ultrasonic.front.distCm.toFixed(1)} / ${snapshot.ultrasonic.right.distCm.toFixed(1)} cm (${snapshot.ultrasonic.anglesDeg.left > 0 ? '+' : ''}${snapshot.ultrasonic.anglesDeg.left}° / 0° / ${snapshot.ultrasonic.anglesDeg.right}°)</td>
    </tr>` : ''}
  `;

  // Planned vs Simulated Trajectory Comparison table
  if (!cmp) {
    compareBody.innerHTML = '<tr><td colspan="2">Belum ada jalur rencana untuk dibandingkan.</td></tr>';
    return;
  }

  compareBody.innerHTML = `
    <tr>
      <th>Planned vs Simulated Distance</th>
      <td>${cmp.plannedDistanceCm.toFixed(2)} cm / ${cmp.simulatedDistanceCm.toFixed(2)} cm</td>
    </tr>
    <tr>
      <th>Planned vs Simulation Duration</th>
      <td>${cmp.plannedDurationSec.toFixed(2)} s / ${cmp.simulationDurationSec.toFixed(2)} s</td>
    </tr>
    <tr>
      <th>Position Deviation (Now / Max)</th>
      <td>${cmp.currentPositionDeviationCm.toFixed(3)} cm / ${cmp.maxPositionDeviationCm.toFixed(3)} cm</td>
    </tr>
    <tr>
      <th>Cross-Track Error (Mean / Max)</th>
      <td>${cmp.meanCrossTrackErrorCm.toFixed(3)} cm / ${cmp.maxCrossTrackErrorCm.toFixed(3)} cm</td>
    </tr>
    <tr>
      <th>Cross-Track RMSE</th>
      <td>${cmp.rmseCrossTrackErrorCm.toFixed(3)} cm</td>
    </tr>
    <tr>
      <th>Final Position Error ke Goal</th>
      <td>${cmp.finalPositionErrorCm.toFixed(3)} cm</td>
    </tr>
  `;
}
