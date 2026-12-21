# A* Robot Planner — User Guide

**A* Robot Planner** is a browser-based robotics engineering workstation for `122 × 122 cm` maze path planning with A\*, differential-drive trajectory and kinematics analysis, fixed-timestep simulation, multi-MCU hardware integration (Arduino Nano & ESP32 family), serial telemetry monitoring, browser-local project persistence, and engineering report export.

---

## 1. Running the Application

### Local Development
Start the included static server from the repository root:

```bash
npm start
```

Open `http://127.0.0.1:4173/index.html` in your browser. A Chromium-based browser (Chrome or Edge) is recommended if you plan to connect physical boards via the Web Serial API.

### Static Web Hosting (GitHub Pages / HTTPS)
The application runs 100% client-side with zero backend dependencies. See [DEPLOYMENT.md](./DEPLOYMENT.md) for deployment instructions.

---

## 2. Workspaces & Controls

Switch between the nine workspaces via the left navigation sidebar (collapsible to an icon rail) or keyboard shortcuts `Alt+1` through `Alt+9`:

1. **Overview (`Alt+1`):** Real-time summary of the active project, A\* path metrics, trajectory timing, simulation state, hardware compatibility status, recent saved projects, and quick navigation actions.
2. **Planner (`Alt+2`):**
   - **Arena Editing:** Select `Tembok (1)`, `Hapus (2)`, `Start (3)`, or `Goal (4)` and click/drag on the canvas. Use `Ctrl+Z` or `Undo` to revert changes.
   - **Grid & Presets:** Switch grid resolution (`1 / 2 / 4 cm`), start orientation (`0° / 90° / 180° / -90°`), C-space safety overlay, or load presets (`G1`, `G2`, `Maze`, `Clear`).
   - **A\* Search Visualization:** Use the bottom dock to run `Mulai A*`, `Jeda/Lanjut`, `Langkah`, or `Reset`, and hover cells to inspect `Open/Closed` membership and `g(n), h(n), f(n)` scores.
   - **Contextual Inspector:** Expand `Dimensi & Margin`, `Roda & Encoder`, or `Profil Gerak & A*` to edit robot geometry and motion limits, or click `Inspector` in the top bar to collapse the panel for maximum canvas area.
3. **Trajectory (`Alt+3`):**
   - Displays six engineering KPIs, six synchronized HiDPI charts (hover any chart to read values at time `t`), differential-drive kinematics (straight motion, pivot turn, arc-turn reference, encoder resolution), segment breakdown, waypoint/heading table, and `.txt` export.
4. **Simulation (`Alt+4`):**
   - Run `Play`, `Pause/Resume`, `Step` (`0.10 s` deterministic step), or `Reset` at `0.25×`–`4×` playback speed.
   - Inspect live robot pose, wheel angular velocities (`ωL`, `ωR`), OBB wall/boundary collision detection, and planned-vs-simulated metrics (position deviation, Cross-Track RMSE, final goal error).
5. **Hardware (`Alt+5`):**
   - Select MCU Family (`Arduino AVR` or `Espressif ESP32`), Board Profile, FQBN/Bootloader, and modular components.
   - Configure pin assignments in the Pin Mapping editor and review the 11-point Compatibility Validator (`PASS`, `WARNING`, or `BLOCKED`) along with SRAM/Flash estimates.
   - Export hardware configuration JSON or click `Generate Firmware (.ino)` (automatically disabled if validation is `BLOCKED`).
6. **Monitor (`Alt+6`):**
   - Connect via `Hubungkan Web Serial` (Chromium over HTTPS/`localhost`) or test Serial Protocol v1 offline via `Mock (Offline)`.
   - Motor outputs remain disarmed by default on connection; use explicit `ARM`, `DISARM`, `E-STOP`, `GO`, and `Clear Fault` controls.
   - Switch **Transport** to **MQTT Wireless (WSS)** to connect an ESP32 robot through EMQX Cloud Serverless (`wss://y0a61260.ala.asia-southeast1.emqxsl.com:8084/mqtt`), enter session credentials (memory-only, never persisted), monitor broker/auth/subscription/ACK/latency diagnostics, and send validated A\* routes with **Transfer A\* Mission**, or select **Mock MQTT (Offline)** to test the wireless protocol without a live broker.
   - Use **Manual Serial Log Fallback** to paste `LOG,t,x,y,yaw,depan` or `x,y` rows to overlay recorded paths on the arena canvas and compute Cross-Track Error.
7. **Projects (`Alt+7`):**
   - Save scenarios locally in browser **IndexedDB** (`Simpan ke IndexedDB` or `Ctrl+S`), create new scenarios, duplicate, rename, delete (with confirmation dialog), export/import versioned JSON (`v1.0.0`, with automatic legacy `0.9.x` migration), and compare saved scenarios side by side.
8. **Reports (`Alt+8`):**
   - Choose any combination of the 15 engineering report sections (or use `Semua` / `Ringkas` presets), inspect the live A4 preview, download standalone HTML, print/save to PDF, or export metadata-rich CSV datasets (Trajectory, Simulation, Telemetry, Hardware/Build).
9. **Settings (`Alt+9`):**
   - Configure functional preferences (arena grid resolution, default serial baud rate, C-space overlay, Inspector/Utility Console visibility), reset robot parameters to baseline defaults, and inspect browser Web Serial / IndexedDB availability.

---

## 3. Bottom Utility Console (`Ctrl+J`)

Toggle the collapsible bottom utility panel from the top bar (`Console`) or with `Ctrl+J` to inspect:
- **Activity log:** Timestamped session actions.
- **Hardware validation:** Live mirror of the active compatibility check results.
- **Serial mirror:** Live mirror of serial console TX/RX traffic.

---

## 4. Safety & Data Integrity Notes

- **Provisional Parameters:** Default chassis dimensions (`12 × 14 cm`), wheel parameters (`r = 3.25 cm`, `L = 13 cm`), pin assignments, and motion profiles are configurable simulation assumptions until calibrated on a physical robot.
- **Data Provenance:** Exports and reports explicitly separate `PLANNED`, `SIMULATED`, `MOCK`, and `PHYSICAL: NOT TESTED` data sources.
- **Hardware Safety:** The web application never flashes firmware automatically and never enables motor outputs upon opening a serial or MQTT connection.
- **4-State Monitor & Board Compatibility:** Workspace **Monitor** memisahkan status **Broker**, **Perangkat**, **Telemetry** (`Fresh` / `Stale` / `Belum Ada`), dan **Status Robot**. `ARM`, `GO`, dan **Uji Gerak Manual (WASD)** hanya aktif ketika perangkat online dan telemetry `Fresh`, sementara `E-STOP` tetap tersedia independen dari kesehatan telemetry. Board keluarga **Arduino AVR** dibatasi ke **USB Serial** / **Mock (Offline)**, sedangkan **MQTT Wireless (WSS)** hanya aktif untuk board keluarga **ESP32**.
