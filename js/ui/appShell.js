/**
 * Workflow-Centric Application Shell & Lightweight Hash Router
 * Manages:
 * - 5 primary workflow areas: Overview, Design Studio (Planner|Trajectory|Simulation),
 *   Hardware (Konfigurasi & Pin | Validasi & Firmware), Live Control, Project & Data (Proyek|Laporan)
 * - Global Settings slide-over drawer (Topbar gear / Ctrl+, / #settings)
 * - Backward-compatible URL hash routing (#planner, #trajectory, #simulation, #monitor, #projects, #reports)
 * - Collapsible sidebar (desktop), slide-over drawer (tablet/mobile), contextual inspector, bottom utility drawer
 * - Native <dialog> confirmation prompts
 */

const $ = (id) => document.getElementById(id);

export const WORKSPACES = [
  { id: 'overview', label: 'Overview' },
  { id: 'studio', label: 'Design Studio' },
  { id: 'hardware', label: 'Hardware' },
  { id: 'live', label: 'Live Control' },
  { id: 'data', label: 'Project & Data' }
];

const STUDIO_TABS = new Set(['planner', 'trajectory', 'simulation']);
const HARDWARE_TABS = new Set(['config', 'firmware']);
const DATA_TABS = new Set(['projects', 'reports']);

const timeFormatter = new Intl.DateTimeFormat('id-ID', {
  hour: '2-digit',
  minute: '2-digit',
  second: '2-digit',
  hour12: false
});

export class AppShellController {
  constructor({ onWorkspaceChange }) {
    this.onWorkspaceChange = onWorkspaceChange;
    this.activeArea = 'studio';
    this.activeStudioTab = 'planner';
    this.activeHardwareTab = 'config';
    this.activeDataTab = 'projects';
    this.activeWorkspace = 'planner'; // Leaf view id for backward-compatible callers
    this.sidebarCollapsed = false;
    this.inspectorOpen = false; // Collapsed by default for maximum Design Studio canvas space
    this.utilityOpen = false;
    this.settingsOpen = false;
    this.activeUtilityTab = 'activity';
    this.activityLogs = [];

    this.#bindShellEvents();
    this.setInspectorOpen(false);
    this.logActivity('A* Robot Planner Workstation siap.');

    // Read initial hash (supports both new #studio/planner and legacy #monitor/#planner hashes)
    const initialRaw = window.location.hash.replace(/^#/, '').toLowerCase();
    if (initialRaw === 'settings') {
      this.navigate('studio', 'planner', false);
      this.setSettingsOpen(true);
    } else if (initialRaw) {
      const parsed = this.parseRoute(initialRaw);
      this.navigate(parsed.area, parsed.subtab, false);
    } else {
      this.navigate('studio', 'planner', false);
    }
  }

  parseRoute(raw) {
    const clean = String(raw || '').trim().toLowerCase().replace(/^#/, '');
    if (!clean) return { area: 'studio', subtab: this.activeStudioTab };

    // Support both slash (#studio/trajectory) and colon (studio:trajectory)
    const parts = clean.split(/[/:]/).filter(Boolean);
    const first = parts[0];
    const second = parts[1] || null;

    if (first === 'overview') return { area: 'overview', subtab: null };
    if (first === 'studio') {
      return { area: 'studio', subtab: STUDIO_TABS.has(second) ? second : this.activeStudioTab };
    }
    if (first === 'planner' || first === 'trajectory' || first === 'simulation') {
      return { area: 'studio', subtab: first };
    }
    if (first === 'hardware') {
      return { area: 'hardware', subtab: HARDWARE_TABS.has(second) ? second : this.activeHardwareTab };
    }
    if (first === 'live' || first === 'monitor') {
      return { area: 'live', subtab: null };
    }
    if (first === 'data') {
      return { area: 'data', subtab: DATA_TABS.has(second) ? second : this.activeDataTab };
    }
    if (first === 'projects' || first === 'reports') {
      return { area: 'data', subtab: first };
    }
    return { area: 'studio', subtab: 'planner' };
  }

  #bindShellEvents() {
    // Primary sidebar + mobile bottom nav buttons
    document.querySelectorAll('[data-workspace]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const parsed = this.parseRoute(btn.dataset.workspace);
        this.navigate(parsed.area, parsed.subtab);
        this.closeMobileNav();
      });
    });

    // Internal segmented tabs: Design Studio
    document.querySelectorAll('[data-studio-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.navigate('studio', btn.dataset.studioTab);
      });
    });

    // Internal segmented tabs: Hardware
    document.querySelectorAll('[data-hw-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.navigate('hardware', btn.dataset.hwTab);
      });
    });

    // Internal segmented tabs: Project & Data
    document.querySelectorAll('[data-data-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.navigate('data', btn.dataset.dataTab);
      });
    });

    // Contextual quick jump buttons
    document.querySelectorAll('[data-jump-workspace]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const raw = btn.dataset.jumpWorkspace;
        if (raw === 'settings') {
          this.setSettingsOpen(true);
          return;
        }
        const parsed = this.parseRoute(raw);
        this.navigate(parsed.area, parsed.subtab);
      });
    });

    document.querySelectorAll('[data-workspace-link]').forEach((link) => {
      link.addEventListener('click', (e) => {
        e.preventDefault();
        const parsed = this.parseRoute(link.dataset.workspaceLink);
        this.navigate(parsed.area, parsed.subtab);
      });
    });

    // Topbar contextual chips & Global Settings drawer
    $('topbar-project-btn')?.addEventListener('click', () => this.navigate('data', 'projects'));
    $('topbar-mcu-chip')?.addEventListener('click', () => this.navigate('hardware', 'config'));
    $('topbar-conn-chip')?.addEventListener('click', () => this.navigate('live'));
    $('btn-topbar-settings')?.addEventListener('click', () => this.setSettingsOpen(!this.settingsOpen));
    $('btn-close-settings')?.addEventListener('click', () => this.setSettingsOpen(false));
    $('settings-backdrop')?.addEventListener('click', () => this.setSettingsOpen(false));

    // Desktop sidebar collapse
    $('btn-sidebar-toggle')?.addEventListener('click', () => {
      this.sidebarCollapsed = !this.sidebarCollapsed;
      $('app-shell').classList.toggle('is-sidebar-collapsed', this.sidebarCollapsed);
      $('btn-sidebar-toggle').setAttribute('aria-expanded', String(!this.sidebarCollapsed));
      this.#notifyResize();
    });

    // Mobile drawer menu
    $('btn-mobile-menu')?.addEventListener('click', () => {
      const open = !$('app-shell').classList.contains('is-mobile-nav-open');
      $('app-shell').classList.toggle('is-mobile-nav-open', open);
      $('btn-mobile-menu').setAttribute('aria-expanded', String(open));
    });

    $('sidebar-backdrop')?.addEventListener('click', () => this.closeMobileNav());

    // Contextual inspector toggle
    $('btn-toggle-inspector')?.addEventListener('click', () => {
      this.setInspectorOpen(!this.inspectorOpen);
      this.#notifyResize();
    });
    $('btn-close-inspector')?.addEventListener('click', () => {
      this.setInspectorOpen(false);
      this.#notifyResize();
    });

    // Bottom utility drawer toggle
    $('btn-toggle-utility')?.addEventListener('click', () => {
      this.setUtilityOpen(!this.utilityOpen);
    });
    $('btn-close-utility')?.addEventListener('click', () => {
      this.setUtilityOpen(false);
    });
    $('btn-clear-activity')?.addEventListener('click', () => {
      this.activityLogs = [];
      this.renderActivityLog();
    });

    // Adjustable Bottom Utility Console height (drag handle + quick -/+ buttons)
    const setUtilityHeight = (px) => {
      const clamped = Math.min(Math.round(window.innerHeight * 0.78), Math.max(120, Math.round(px)));
      document.documentElement.style.setProperty('--utility-height', `${clamped}px`);
      const panel = $('utility-panel');
      if (panel) {
        panel.style.height = `${clamped}px`;
        panel.style.maxHeight = '78dvh';
      }
      this.#notifyResize();
    };
    $('btn-util-grow')?.addEventListener('click', () => {
      const cur = $('utility-panel')?.getBoundingClientRect().height || 220;
      setUtilityHeight(cur + 90);
    });
    $('btn-util-shrink')?.addEventListener('click', () => {
      const cur = $('utility-panel')?.getBoundingClientRect().height || 220;
      setUtilityHeight(cur - 90);
    });
    const utilHandle = $('utility-resize-handle');
    if (utilHandle) {
      let startY = 0;
      let startH = 0;
      const onMove = (ev) => {
        setUtilityHeight(startH + (startY - ev.clientY));
      };
      const onUp = (ev) => {
        utilHandle.classList.remove('is-dragging');
        if (utilHandle.hasPointerCapture?.(ev.pointerId)) utilHandle.releasePointerCapture(ev.pointerId);
        window.removeEventListener('pointermove', onMove);
        window.removeEventListener('pointerup', onUp);
        window.removeEventListener('pointercancel', onUp);
      };
      utilHandle.addEventListener('pointerdown', (ev) => {
        ev.preventDefault();
        startY = ev.clientY;
        startH = $('utility-panel')?.getBoundingClientRect().height || 220;
        utilHandle.classList.add('is-dragging');
        utilHandle.setPointerCapture?.(ev.pointerId);
        window.addEventListener('pointermove', onMove);
        window.addEventListener('pointerup', onUp);
        window.addEventListener('pointercancel', onUp);
      });
    }

    // Utility drawer tabs
    document.querySelectorAll('[data-util-tab]').forEach((tab) => {
      tab.addEventListener('click', () => {
        this.activeUtilityTab = tab.dataset.utilTab;
        document.querySelectorAll('[data-util-tab]').forEach((t) => {
          t.setAttribute('aria-selected', String(t.dataset.utilTab === this.activeUtilityTab));
        });
        $('util-panel-activity').hidden = this.activeUtilityTab !== 'activity';
        $('util-panel-validation').hidden = this.activeUtilityTab !== 'validation';
        $('util-panel-serial').hidden = this.activeUtilityTab !== 'serial';
      });
    });

    // Sync Settings toggles
    $('set-show-inspector')?.addEventListener('change', (e) => {
      this.setInspectorOpen(e.target.checked);
      this.#notifyResize();
    });
    $('set-show-utility')?.addEventListener('change', (e) => {
      this.setUtilityOpen(e.target.checked);
    });

    // Browser hash navigation
    window.addEventListener('hashchange', () => {
      const raw = window.location.hash.replace(/^#/, '').toLowerCase();
      if (raw === 'settings') {
        this.setSettingsOpen(true);
        return;
      }
      const parsed = this.parseRoute(raw);
      this.navigate(parsed.area, parsed.subtab, false);
    });

    // Keyboard shortcuts: Alt+1..5 areas, Ctrl+J console, Ctrl+, settings, Esc close drawers
    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape') {
        this.closeMobileNav();
        if (this.settingsOpen) this.setSettingsOpen(false);
        return;
      }
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'j') {
        e.preventDefault();
        this.setUtilityOpen(!this.utilityOpen);
        return;
      }
      if ((e.ctrlKey || e.metaKey) && e.key === ',') {
        e.preventDefault();
        this.setSettingsOpen(!this.settingsOpen);
        return;
      }
      if (e.altKey && !e.ctrlKey && !e.metaKey) {
        const idx = Number(e.key) - 1;
        if (idx >= 0 && idx < WORKSPACES.length) {
          e.preventDefault();
          const ws = WORKSPACES[idx];
          const parsed = this.parseRoute(ws.id);
          this.navigate(parsed.area, parsed.subtab);
        }
      }
    });
  }

  #notifyResize() {
    if (this.activeArea === 'studio' && (this.activeStudioTab === 'planner' || this.activeStudioTab === 'simulation')) {
      setTimeout(() => {
        if (typeof this.onWorkspaceChange === 'function') {
          this.onWorkspaceChange(this.activeWorkspace);
        }
      }, 220);
    }
  }

  closeMobileNav() {
    $('app-shell')?.classList.remove('is-mobile-nav-open');
    $('btn-mobile-menu')?.setAttribute('aria-expanded', 'false');
  }

  setSettingsOpen(open) {
    this.settingsOpen = Boolean(open);
    const drawer = $('view-settings');
    const backdrop = $('settings-backdrop');
    if (drawer) drawer.hidden = !this.settingsOpen;
    if (backdrop) backdrop.hidden = !this.settingsOpen;
    $('btn-topbar-settings')?.setAttribute('aria-expanded', String(this.settingsOpen));
    if (this.settingsOpen) {
      $('btn-close-settings')?.focus();
    }
  }

  setInspectorOpen(open) {
    this.inspectorOpen = Boolean(open);
    const stage = $('workspace-stage-shell');
    stage?.classList.toggle('is-inspector-hidden', !this.inspectorOpen);
    $('btn-toggle-inspector')?.setAttribute('aria-pressed', String(this.inspectorOpen));
    const chk = $('set-show-inspector');
    if (chk) chk.checked = this.inspectorOpen;
  }

  setUtilityOpen(open) {
    this.utilityOpen = Boolean(open);
    $('utility-panel').hidden = !this.utilityOpen;
    $('app-shell')?.classList.toggle('has-utility-open', this.utilityOpen);
    $('btn-toggle-utility')?.setAttribute('aria-pressed', String(this.utilityOpen));
    const chk = $('set-show-utility');
    if (chk) chk.checked = this.utilityOpen;
  }

  setStudioStale(isStale, reason = 'Data perlu dihitung ulang') {
    const pill = $('studio-stale-pill');
    const text = $('studio-stale-text');
    if (!pill) return;
    pill.hidden = !isStale;
    if (text && reason) text.textContent = reason;
  }

  // Backward-compatible alias for older callers
  setWorkspace(wsId, updateHash = true) {
    if (wsId === 'settings') {
      this.setSettingsOpen(true);
      return;
    }
    const parsed = this.parseRoute(wsId);
    this.navigate(parsed.area, parsed.subtab, updateHash);
  }

  navigate(area, subtab = null, updateHash = true) {
    this.activeArea = area;
    if (area === 'studio' && STUDIO_TABS.has(subtab)) {
      this.activeStudioTab = subtab;
    } else if (area === 'hardware' && HARDWARE_TABS.has(subtab)) {
      this.activeHardwareTab = subtab;
    } else if (area === 'data' && DATA_TABS.has(subtab)) {
      this.activeDataTab = subtab;
    }

    // Resolve leaf workspace id for downstream callbacks (main.js, chartSuite, renderer, etc.)
    let leafId = area;
    let hashStr = area;
    let topbarTitle = 'Design Studio';

    if (area === 'overview') {
      leafId = 'overview';
      hashStr = 'overview';
      topbarTitle = 'Overview';
    } else if (area === 'studio') {
      leafId = this.activeStudioTab;
      hashStr = `studio/${this.activeStudioTab}`;
      const subLabels = { planner: 'Planner', trajectory: 'Trajectory', simulation: 'Simulation' };
      topbarTitle = `Design Studio · ${subLabels[this.activeStudioTab]}`;
    } else if (area === 'hardware') {
      leafId = 'hardware';
      hashStr = this.activeHardwareTab === 'config' ? 'hardware' : `hardware/${this.activeHardwareTab}`;
      topbarTitle = this.activeHardwareTab === 'firmware' ? 'Hardware · Firmware' : 'Hardware';
    } else if (area === 'live') {
      leafId = 'monitor';
      hashStr = 'live';
      topbarTitle = 'Live Control';
    } else if (area === 'data') {
      leafId = this.activeDataTab;
      hashStr = `data/${this.activeDataTab}`;
      topbarTitle = this.activeDataTab === 'reports' ? 'Project & Data · Laporan' : 'Project & Data';
    }

    this.activeWorkspace = leafId;

    // 1. Update primary sidebar + mobile bottom nav aria-current
    document.querySelectorAll('[data-workspace]').forEach((btn) => {
      btn.setAttribute('aria-current', btn.dataset.workspace === area ? 'page' : 'false');
    });

    // 2. Update internal segmented tabs
    document.querySelectorAll('[data-studio-tab]').forEach((btn) => {
      btn.setAttribute('aria-selected', String(btn.dataset.studioTab === this.activeStudioTab));
    });
    document.querySelectorAll('[data-hw-tab]').forEach((btn) => {
      btn.setAttribute('aria-selected', String(btn.dataset.hwTab === this.activeHardwareTab));
    });
    document.querySelectorAll('[data-data-tab]').forEach((btn) => {
      btn.setAttribute('aria-selected', String(btn.dataset.dataTab === this.activeDataTab));
    });

    // 3. Update topbar title & inspector button visibility (only on canvas stage modes)
    const usesStage = area === 'studio' && (this.activeStudioTab === 'planner' || this.activeStudioTab === 'simulation');
    const titleEl = $('topbar-workspace-title');
    if (titleEl) titleEl.textContent = topbarTitle;
    const inspBtn = $('btn-toggle-inspector');
    if (inspBtn) inspBtn.hidden = !usesStage;

    // 4. Toggle workflow subbars
    if ($('studio-subbar')) $('studio-subbar').hidden = area !== 'studio';
    if ($('data-subbar')) $('data-subbar').hidden = area !== 'data';

    // 5. Toggle stage shell vs full-page views
    const stageShell = $('workspace-stage-shell');
    if (stageShell) stageShell.hidden = !usesStage;

    const pageIds = ['overview', 'trajectory', 'hardware', 'monitor', 'projects', 'reports'];
    for (const pid of pageIds) {
      const el = $(`view-${pid}`);
      if (el) el.hidden = leafId !== pid;
    }

    // Toggle Hardware internal sub-panels
    if (area === 'hardware') {
      if ($('hw-panel-config')) $('hw-panel-config').hidden = this.activeHardwareTab !== 'config';
      if ($('hw-panel-firmware')) $('hw-panel-firmware').hidden = this.activeHardwareTab !== 'firmware';
    }

    // Configure shared Stage for Planner vs Simulation
    if (usesStage) {
      const isPlanner = this.activeStudioTab === 'planner';
      $('planner-toolbar').hidden = !isPlanner;
      $('inspector-planner').hidden = !isPlanner;
      $('inspector-simulation').hidden = isPlanner;
      $('inspector-header-title').textContent = isPlanner
        ? 'Robot & Planner Inspector'
        : 'Differential Drive Simulation';
    }

    if (updateHash && window.location.hash !== `#${hashStr}`) {
      try {
        history.replaceState(null, '', `#${hashStr}`);
      } catch {
        // Ignore in restricted environments
      }
    }

    if (typeof this.onWorkspaceChange === 'function') {
      this.onWorkspaceChange(leafId);
    }
  }

  logActivity(message) {
    const stamp = timeFormatter.format(new Date());
    this.activityLogs.push(`[${stamp}] ${message}`);
    if (this.activityLogs.length > 80) {
      this.activityLogs.shift();
    }
    this.renderActivityLog();
  }

  renderActivityLog() {
    const el = $('util-panel-activity');
    if (!el) return;
    el.textContent = this.activityLogs.length > 0
      ? this.activityLogs.join('\n')
      : 'Belum ada log aktivitas.';
    el.scrollTop = el.scrollHeight;
  }

  updateUtilityMirrors({ validationText, serialText }) {
    const valEl = $('util-panel-validation');
    if (valEl && validationText !== undefined) {
      valEl.textContent = validationText;
    }
    const serEl = $('util-panel-serial');
    if (serEl && serialText !== undefined) {
      serEl.textContent = serialText;
      serEl.scrollTop = serEl.scrollHeight;
    }
  }

  setDirtyState(isDirty, projectName) {
    const dot = $('topbar-save-dot');
    if (dot) dot.dataset.dirty = isDirty ? 'true' : 'false';

    const nameEl = $('topbar-project-name');
    if (nameEl && projectName) nameEl.textContent = projectName;

    const badge = $('proj-dirty-badge');
    if (badge) {
      badge.dataset.state = isDirty ? 'warning' : 'ok';
      badge.textContent = isDirty ? 'Belum disimpan' : 'Tersinkron';
    }
  }
}

/**
 * Accessible native <dialog> confirmation helper (non-blocking alternative to window.confirm).
 */
export function showConfirmDialog({ title, message, confirmLabel = 'Lanjutkan', danger = true }) {
  return new Promise((resolve) => {
    const dialog = $('confirm-dialog');
    if (!dialog || typeof dialog.showModal !== 'function') {
      resolve(true);
      return;
    }

    $('confirm-dialog-title').textContent = title;
    $('confirm-dialog-message').textContent = message;
    const okBtn = $('confirm-dialog-ok');
    const cancelBtn = $('confirm-dialog-cancel');
    okBtn.textContent = confirmLabel;
    okBtn.className = danger ? 'btn btn-danger' : 'btn btn-primary';

    const cleanup = (result) => {
      okBtn.removeEventListener('click', onOk);
      cancelBtn.removeEventListener('click', onCancel);
      dialog.removeEventListener('cancel', onCancel);
      if (dialog.open) dialog.close();
      resolve(result);
    };

    const onOk = () => cleanup(true);
    const onCancel = (e) => {
      if (e) e.preventDefault();
      cleanup(false);
    };

    okBtn.addEventListener('click', onOk);
    cancelBtn.addEventListener('click', onCancel);
    dialog.addEventListener('cancel', onCancel);
    dialog.showModal();
  });
}
