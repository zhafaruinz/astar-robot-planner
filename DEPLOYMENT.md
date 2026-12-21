# Deployment Guide (Static Hosting & GitHub Pages)

**A* Robot Planner** is built with Vanilla HTML, CSS, and JavaScript ES Modules with no backend, no mandatory build step, and no embedded credentials. It can be deployed directly to **GitHub Pages** or any static HTTPS hosting provider.

---

## 1. Static Hosting Compatibility

- **Relative Asset Paths (`./`):** All stylesheets (`./css/*.css`), entry scripts (`./js/main.js`), and ES module imports use relative paths, ensuring full compatibility on both root domains (`https://<user>.github.io/`) and repository subpaths (`https://<user>.github.io/<repo>/`).
- **Hash-Based Workspace Routing (`#overview` – `#settings`):** Workspace navigation uses URL fragments (`#planner`, `#trajectory`, `#simulation`, `#hardware`, `#monitor`, `#projects`, `#reports`, `#settings`, `#overview`), avoiding 404 responses on page reload without server-side URL rewriting.
- **`.nojekyll`:** Included in the repository root so GitHub Pages serves ES module files directly without Jekyll processing.
- **Client-Side Persistence:** Project management stores scenarios locally in browser **IndexedDB** (`astar_robot_planner_db`) without requiring an external database.
- **HTTPS & Web Serial Feature Detection:**
  - GitHub Pages automatically serves content over **HTTPS**, which is required by the Web Serial API.
  - The application dynamically detects `'serial' in navigator`. On browsers without Web Serial support (such as Firefox, Safari, or mobile browsers), the Web Serial connect button is disabled with an informative tooltip while Mock mode, manual log import, planning, simulation, firmware generation, and reporting remain fully functional.

---

## 2. Deploying to GitHub Pages via GitHub Actions

1. Push the repository to the `main` branch on GitHub.
2. Open **Settings → Pages** in your GitHub repository.
3. Under **Build and deployment → Source**, select **GitHub Actions**.
4. The workflow in [.github/workflows/deploy-pages.yml](./.github/workflows/deploy-pages.yml) bundles `index.html`, `.nojekyll`, `css/`, and `js/` into `_site` and deploys it automatically on pushes to `main` (or manually via `workflow_dispatch`).

---

## 3. Local Development Server

Run the included Node.js static server locally:

```bash
npm start
```

Then open `http://127.0.0.1:4173/index.html`.
