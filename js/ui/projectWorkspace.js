import {
  buildProjectRecord,
  decodeWallBits,
  generateProjectId,
  validateAndMigrateProject
} from '../data/projectSchema.js';
import { ProjectStorage } from '../data/projectStorage.js';
import {
  exportHardwareBuildCsv,
  exportProjectJsonString,
  exportSimulationLogCsv,
  exportTelemetryCsv,
  exportTrajectoryCsv
} from '../data/dataExporter.js';
import {
  REPORT_SECTIONS,
  generateEngineeringReportHtml,
  openPdfPrintReport
} from '../data/engineeringReport.js';
import { CHART_DEFINITIONS } from './chartRenderer.js';
import { downloadTextFile } from '../export/reportGenerator.js';
import { showToast } from './controls.js';
import { showConfirmDialog } from './appShell.js';

const $ = (id) => document.getElementById(id);
const dateFormatter = new Intl.DateTimeFormat('id-ID', {
  day: '2-digit',
  month: 'short',
  hour: '2-digit',
  minute: '2-digit',
  hour12: false
});

export class ProjectWorkspaceController {
  constructor({ getFullState, applyLoadedProject, toastRegion, onStateChange = null }) {
    this.getFullState = getFullState;
    this.applyLoadedProject = applyLoadedProject;
    this.toastRegion = toastRegion;
    this.onStateChange = onStateChange;
    this.storage = new ProjectStorage();
    this.activeProjectId = generateProjectId();
    this.activeProjectCreatedAt = new Date().toISOString();
    this.activeProjectUpdatedAt = this.activeProjectCreatedAt;
    this.isDirty = false;
    this.savedProjects = [];

    this.#mountSectionCheckboxes();
    this.#bindEvents();
    this.refreshSavedList();
  }

  #mountSectionCheckboxes() {
    const box = $('report-section-list');
    box.innerHTML = '';
    for (const sec of REPORT_SECTIONS) {
      const lbl = document.createElement('label');
      lbl.className = 'report-sec-item';
      const cb = document.createElement('input');
      cb.type = 'checkbox';
      cb.value = sec.id;
      cb.checked = sec.defaultSelected;
      cb.dataset.reportSection = sec.id;
      const span = document.createElement('span');
      span.textContent = sec.label;
      lbl.append(cb, span);
      box.appendChild(lbl);
    }
  }

  #getSelectedReportSections() {
    return Array.from(document.querySelectorAll('[data-report-section]:checked')).map((c) => c.value);
  }

  #buildCurrentRecord() {
    const full = this.getFullState();
    const nameInput = $('proj-name-input');
    const name = (nameInput?.value || 'Maze Panduan Default').trim();

    return buildProjectRecord({
      id: this.activeProjectId,
      name,
      createdAt: this.activeProjectCreatedAt,
      cell: full.cell,
      N: full.N,
      wall: full.wall,
      start: full.start,
      goal: full.goal,
      startHeading: full.startHeading,
      showSafety: full.showSafety,
      params: full.params,
      planSummary: full.planResult,
      trajectorySummary: full.trajectory ? full.trajectory.summary : null,
      simulationSnapshot: full.simSnapshot,
      hardwareConfig: full.hwConfig,
      hardwareValidation: full.hwValidation,
      serialLogRaw: full.serialLogRaw,
      serialLogSource: full.serialLogSource
    });
  }

  #bindEvents() {
    $('btn-proj-new').addEventListener('click', () => {
      this.activeProjectId = generateProjectId();
      this.activeProjectCreatedAt = new Date().toISOString();
      this.isDirty = true;
      $('proj-name-input').value = `Skenario Baru ${this.savedProjects.length + 1}`;
      $('proj-status-msg').textContent = 'Proyek baru disiapkan (belum disimpan).';
      showToast(this.toastRegion, { message: 'Proyek baru dibuat. Klik Simpan untuk menyimpan ke IndexedDB.' });
      this.#notifyChange('Proyek baru dibuat (belum disimpan).');
    });

    $('btn-proj-save').addEventListener('click', async () => {
      await this.saveActiveProject();
    });

    $('proj-name-input')?.addEventListener('input', () => {
      this.isDirty = true;
      this.#notifyChange();
    });

    $('btn-proj-duplicate').addEventListener('click', async () => {
      const exists = this.savedProjects.some((p) => p.id === this.activeProjectId);
      if (!exists) {
        await this.storage.saveProject(this.#buildCurrentRecord());
      }
      const dup = await this.storage.duplicateProject(this.activeProjectId);
      if (dup) {
        this.activeProjectId = dup.id;
        this.activeProjectCreatedAt = dup.createdAt;
        $('proj-name-input').value = dup.name;
        await this.refreshSavedList();
        $('proj-status-msg').textContent = `Diduplikasi: ${dup.name}`;
        showToast(this.toastRegion, { message: `Proyek diduplikasi menjadi "${dup.name}".` });
      }
    });

    $('btn-proj-rename').addEventListener('click', async () => {
      const newName = $('proj-name-input').value.trim();
      if (!newName) return;
      const updated = await this.storage.renameProject(this.activeProjectId, newName);
      if (updated) {
        await this.refreshSavedList();
        $('proj-status-msg').textContent = `Nama diperbarui: ${updated.name}`;
        showToast(this.toastRegion, { message: `Proyek diganti nama menjadi "${updated.name}".` });
      } else {
        showToast(this.toastRegion, { message: 'Simpan proyek terlebih dahulu sebelum mengganti nama.', tone: 'warning' });
      }
    });

    $('btn-proj-export-json').addEventListener('click', () => {
      const rec = this.#buildCurrentRecord();
      const slug = rec.name.toLowerCase().replace(/[^a-z0-9]+/g, '_').replace(/^_|_$/g, '') || 'project';
      downloadTextFile(`${slug}_v1.json`, exportProjectJsonString(rec));
      showToast(this.toastRegion, { message: `Proyek diekspor sebagai ${slug}_v1.json.` });
    });

    $('btn-proj-import-json').addEventListener('click', () => {
      $('proj-import-file').click();
    });

    $('proj-import-file').addEventListener('change', async (e) => {
      const file = e.target.files?.[0];
      e.target.value = '';
      if (!file) return;
      try {
        const text = await file.text();
        await this.importJsonText(text);
      } catch (err) {
        showToast(this.toastRegion, { message: `Gagal membaca file: ${err.message}`, tone: 'error' });
      }
    });

    // Data CSV Exporters
    $('btn-csv-trajectory').addEventListener('click', () => {
      const full = this.getFullState();
      const csv = exportTrajectoryCsv({
        projectName: $('proj-name-input').value,
        trajectory: full.trajectory,
        hwConfig: full.hwConfig
      });
      downloadTextFile('trajectory_planned.csv', csv);
      showToast(this.toastRegion, { message: 'trajectory_planned.csv berhasil diunduh.' });
    });

    $('btn-csv-sim').addEventListener('click', () => {
      const full = this.getFullState();
      const csv = exportSimulationLogCsv({
        projectName: $('proj-name-input').value,
        simSnapshot: full.simSnapshot,
        hwConfig: full.hwConfig
      });
      downloadTextFile('simulation_log.csv', csv);
      showToast(this.toastRegion, { message: 'simulation_log.csv berhasil diunduh.' });
    });

    $('btn-csv-telemetry').addEventListener('click', () => {
      const full = this.getFullState();
      const csv = exportTelemetryCsv({
        projectName: $('proj-name-input').value,
        parsedLog: full.parsedLog,
        logSource: full.serialLogSource,
        hwConfig: full.hwConfig
      });
      downloadTextFile('telemetry_log.csv', csv);
      showToast(this.toastRegion, { message: 'telemetry_log.csv berhasil diunduh.' });
    });

    $('btn-csv-hardware').addEventListener('click', () => {
      const full = this.getFullState();
      const csv = exportHardwareBuildCsv({
        projectName: $('proj-name-input').value,
        hwConfig: full.hwConfig,
        hwValidation: full.hwValidation
      });
      downloadTextFile('hardware_build_report.csv', csv);
      showToast(this.toastRegion, { message: 'hardware_build_report.csv berhasil diunduh.' });
    });

    // Selective Report Section shortcuts
    $('btn-rep-all').addEventListener('click', () => {
      document.querySelectorAll('[data-report-section]').forEach((c) => { c.checked = true; });
    });
    $('btn-rep-compact').addEventListener('click', () => {
      const compact = new Set(['project_info', 'maze_repr', 'path_results', 'trajectory_plan', 'sim_results', 'hw_compat', 'limitations']);
      document.querySelectorAll('[data-report-section]').forEach((c) => { c.checked = compact.has(c.value); });
    });

    $('btn-rep-html').addEventListener('click', () => {
      const html = this.buildReportHtml(true);
      const slug = ($('proj-name-input').value || 'report').toLowerCase().replace(/[^a-z0-9]+/g, '_');
      downloadTextFile(`engineering_report_${slug}.html`, html);
      $('report-status-msg').textContent = `Laporan HTML (${this.#getSelectedReportSections().length} bagian) selesai diunduh.`;
      showToast(this.toastRegion, { message: 'Laporan Engineering HTML berhasil diunduh.' });
    });

    $('btn-rep-pdf').addEventListener('click', () => {
      $('report-status-msg').textContent = 'Menyiapkan dokumen cetak PDF…';
      const html = this.buildReportHtml(true);
      openPdfPrintReport(html);
      $('report-status-msg').textContent = `Dialog Print-to-PDF siap (${this.#getSelectedReportSections().length} bagian).`;
      this.#notifyChange('Membuka dialog Print-to-PDF.');
    });

    $('btn-rep-preview')?.addEventListener('click', () => {
      this.updateReportPreview();
      $('report-status-msg').textContent = `Pratinjau laporan diperbarui (${this.#getSelectedReportSections().length} bagian).`;
    });
  }

  async saveActiveProject() {
    try {
      const rec = this.#buildCurrentRecord();
      await this.storage.saveProject(rec);
      this.activeProjectUpdatedAt = rec.updatedAt;
      this.isDirty = false;
      await this.refreshSavedList();
      $('proj-status-msg').textContent = `Tersimpan (${this.storage.getBackendName()}): ${rec.name}`;
      showToast(this.toastRegion, { message: `Proyek "${rec.name}" berhasil disimpan.` });
      this.#notifyChange(`Proyek "${rec.name}" disimpan ke ${this.storage.getBackendName()}.`);
      return rec;
    } catch (err) {
      showToast(this.toastRegion, { message: `Gagal menyimpan: ${err.message}`, tone: 'error' });
      return null;
    }
  }

  markDirty() {
    this.isDirty = true;
    this.#notifyChange();
  }

  #notifyChange(logMsg = null) {
    if (typeof this.onStateChange === 'function') {
      this.onStateChange({
        isDirty: this.isDirty,
        projectName: ($('proj-name-input')?.value || 'Maze Panduan Default').trim(),
        savedProjects: this.savedProjects,
        logMsg
      });
    }
  }

  updateReportPreview() {
    const frame = $('report-preview-frame');
    if (!frame) return;
    frame.srcdoc = this.buildReportHtml(true);
  }

  async importJsonText(rawText) {
    const errBox = $('proj-import-error');
    try {
      const rawObj = JSON.parse(rawText);
      const check = validateAndMigrateProject(rawObj);
      if (!check.ok) {
        errBox.hidden = false;
        errBox.querySelector('.notice-text').textContent = check.error;
        showToast(this.toastRegion, { message: check.error, tone: 'error' });
        return { ok: false, error: check.error };
      }

      errBox.hidden = true;
      const proj = check.project;
      await this.storage.saveProject(proj);
      this.#loadRecordIntoApp(proj);
      await this.refreshSavedList();
      const migNote = check.migratedFrom ? ` (dimigrasi dari ${check.migratedFrom} → ${proj.schemaVersion})` : '';
      $('proj-status-msg').textContent = `Diimpor: ${proj.name}${migNote}`;
      showToast(this.toastRegion, { message: `Proyek "${proj.name}" berhasil diimpor${migNote}.` });
      return { ok: true, project: proj, migratedFrom: check.migratedFrom };
    } catch (err) {
      const msg = `JSON tidak valid: ${err.message}`;
      errBox.hidden = false;
      errBox.querySelector('.notice-text').textContent = msg;
      showToast(this.toastRegion, { message: msg, tone: 'error' });
      return { ok: false, error: msg };
    }
  }

  #loadRecordIntoApp(proj) {
    this.activeProjectId = proj.id;
    this.activeProjectCreatedAt = proj.createdAt;
    this.activeProjectUpdatedAt = proj.updatedAt || proj.createdAt;
    this.isDirty = false;
    $('proj-name-input').value = proj.name;
    const wall = decodeWallBits(proj.maze.wallBits, proj.maze.N * proj.maze.N);
    this.applyLoadedProject({
      cell: proj.maze.cell,
      N: proj.maze.N,
      wall,
      start: proj.maze.start,
      goal: proj.maze.goal,
      startHeading: proj.maze.startHeading,
      showSafety: proj.maze.showSafety,
      params: proj.robot.params,
      hardware: proj.hardware,
      serialLogRaw: proj.serialLog?.rawText || '',
      serialLogSource: proj.serialLog?.source || 'manual_import'
    });
    this.#notifyChange(`Proyek "${proj.name}" dimuat.`);
  }

  async loadProjectById(id) {
    const rec = await this.storage.getProject(id);
    if (!rec) return false;
    this.#loadRecordIntoApp(rec);
    $('proj-status-msg').textContent = `Dimuat: ${rec.name}`;
    showToast(this.toastRegion, { message: `Proyek "${rec.name}" berhasil dimuat.` });
    this.renderDashboardAndList();
    return true;
  }

  buildReportHtml(includeCanvasImages = true) {
    const full = this.getFullState();
    let arenaImageDataUrl = null;
    const chartImages = [];

    if (includeCanvasImages) {
      const arenaCv = $('arena-canvas');
      if (arenaCv && arenaCv.width > 0) {
        try { arenaImageDataUrl = arenaCv.toDataURL('image/png'); } catch { /* ignore */ }
      }
      for (const def of CHART_DEFINITIONS) {
        const cv = $(def.id);
        if (cv && cv.width > 0) {
          try { chartImages.push({ title: def.title, url: cv.toDataURL('image/png') }); } catch { /* ignore */ }
        }
      }
    }

    return generateEngineeringReportHtml({
      projectName: $('proj-name-input').value || 'A* Robot Planner',
      selectedSections: this.#getSelectedReportSections(),
      planResult: full.planResult,
      trajectory: full.trajectory,
      simSnapshot: full.simSnapshot,
      params: full.params,
      cell: full.cell,
      N: full.N,
      start: full.start,
      goal: full.goal,
      startHeading: full.startHeading,
      hwConfig: full.hwConfig,
      hwValidation: full.hwValidation,
      parsedLog: full.parsedLog,
      logMetrics: full.logMetrics,
      logSource: full.serialLogSource,
      arenaImageDataUrl,
      chartImages
    });
  }

  async refreshSavedList() {
    this.savedProjects = await this.storage.listProjects();
    this.renderDashboardAndList();
    this.#notifyChange();
  }

  renderDashboardAndList() {
    const full = this.getFullState();
    const dashBody = $('results-dashboard-body');
    if (dashBody) {
      const p = full.planResult;
      const t = full.trajectory?.summary;
      const s = full.simSnapshot?.state;
      const c = full.simSnapshot?.comparison;
      const hw = full.hwValidation;

      dashBody.innerHTML = `
        <tr><th>Path Length (Planned)</th><td>${p ? `${p.len.toFixed(1)} cm (${p.turns} belokan)` : '--'}</td></tr>
        <tr><th>Est. Trajectory Time / Sim Time</th><td>${t ? `${t.totalTimeSec.toFixed(2)} s` : '--'} / ${s ? `${s.t.toFixed(2)} s (${s.status})` : '--'}</td></tr>
        <tr><th>Max Velocity / Acceleration</th><td>${t ? `${t.maxLinearVelCmS.toFixed(1)} cm/s | ${t.maxLinearAccCmS2.toFixed(0)} cm/s²` : '--'}</td></tr>
        <tr><th>Cross-Track RMSE / Final Error</th><td>${c ? `${c.rmseCrossTrackErrorCm.toFixed(3)} cm / ${c.finalPositionErrorCm.toFixed(3)} cm` : '--'}</td></tr>
        <tr><th>Hardware Compatibility</th><td>${hw ? hw.status : '--'} (${full.hwConfig?.boardId || ''})</td></tr>
        <tr><th>Firmware Build / Physical Test</th><td>Verified via CLI (Nano/ESP32) | Physical: NOT TESTED</td></tr>
      `;
    }

    // Saved projects list
    const countBadge = $('proj-count-badge');
    if (countBadge) {
      countBadge.textContent = `${this.savedProjects.length} proyek`;
    }

    const listEl = $('saved-projects-list');
    if (listEl) {
      if (this.savedProjects.length === 0) {
        listEl.innerHTML = '<tr><td colspan="5">Belum ada proyek tersimpan di IndexedDB. Klik "Simpan ke IndexedDB" untuk menyimpan skenario saat ini.</td></tr>';
      } else {
        listEl.innerHTML = this.savedProjects.map((proj) => {
          const isCurrent = proj.id === this.activeProjectId;
          const len = proj.metrics?.pathLengthCm != null ? `${proj.metrics.pathLengthCm.toFixed(0)} cm` : '--';
          const timeStr = proj.metrics?.estimatedTrajectoryTimeSec != null ? `${proj.metrics.estimatedTrajectoryTimeSec.toFixed(1)} s` : '--';
          const updatedStr = proj.updatedAt ? dateFormatter.format(new Date(proj.updatedAt)) : '--';
          return `<tr>
            <td><strong>${proj.name}</strong>${isCurrent ? ' <span class="badge">Aktif</span>' : ''}</td>
            <td class="mono">${len}</td>
            <td class="mono">${timeStr}</td>
            <td class="mono">${updatedStr}</td>
            <td>
              <div class="table-actions">
                <button type="button" class="btn btn-sm" data-load-proj="${proj.id}">Muat</button>
                <button type="button" class="btn btn-danger btn-sm" data-del-proj="${proj.id}" data-del-name="${proj.name}">Hapus</button>
              </div>
            </td>
          </tr>`;
        }).join('');

        listEl.querySelectorAll('[data-load-proj]').forEach((btn) => {
          btn.addEventListener('click', () => this.loadProjectById(btn.dataset.loadProj));
        });

        listEl.querySelectorAll('[data-del-proj]').forEach((btn) => {
          btn.addEventListener('click', async () => {
            const ok = await showConfirmDialog({
              title: 'Hapus Proyek Tersimpan?',
              message: `Proyek "${btn.dataset.delName || 'ini'}" akan dihapus permanen dari penyimpanan lokal IndexedDB.`,
              confirmLabel: 'Hapus Proyek',
              danger: true
            });
            if (!ok) return;
            await this.storage.deleteProject(btn.dataset.delProj);
            await this.refreshSavedList();
            showToast(this.toastRegion, { message: 'Proyek dihapus dari penyimpanan lokal.' });
            this.#notifyChange('Proyek dihapus dari IndexedDB.');
          });
        });
      }
    }

    // Scenario comparison table across saved projects
    const cmpBody = $('scenario-compare-body');
    if (cmpBody) {
      if (this.savedProjects.length === 0) {
        cmpBody.innerHTML = '<tr><td colspan="5">Simpan minimal 2 skenario untuk membandingkan hasil.</td></tr>';
      } else {
        cmpBody.innerHTML = this.savedProjects.map((proj) => {
          const m = proj.metrics || {};
          return `<tr>
            <td>${proj.name}</td>
            <td class="mono">${m.pathLengthCm != null ? `${m.pathLengthCm.toFixed(0)} cm` : '--'}</td>
            <td class="mono">${m.turns != null ? m.turns : '--'}</td>
            <td class="mono">${m.estimatedTrajectoryTimeSec != null ? `${m.estimatedTrajectoryTimeSec.toFixed(1)}s` : '--'}</td>
            <td class="mono">${m.hardwareCompatibility || '--'}</td>
          </tr>`;
        }).join('');
      }
    }
  }

  getDiagnostics() {
    return {
      backend: this.storage.getBackendName(),
      activeProjectId: this.activeProjectId,
      savedCount: this.savedProjects.length,
      savedNames: this.savedProjects.map((p) => p.name)
    };
  }
}
