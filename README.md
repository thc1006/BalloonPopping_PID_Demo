# BalloonPopping_PID_Demo

A fixed 16:9 desktop-style static frontend for the Balloon Popping Challenge workshop.
It is designed for a live PI → PID demonstration and can be deployed directly to GitHub Pages.

## What is included

- `site/index.html` — interactive Control Lab with configurable P / PI / PID gains
- `site/compare.html` — synchronized PI and PID replay
- `site/guide.html` — presentation runbook, shortcuts, and backup videos
- `site/assets/app.css` — fixed 16:9 desktop application UI
- `site/assets/app.js` — browser-only one-axis Roll teaching simulation
- `.github/workflows/pages.yml` — GitHub Pages deployment workflow

## Run locally

```bash
cd site
python -m http.server 4173
```

Open:

```text
http://localhost:4173/
```

No Python packages, Node.js packages, API server, database, or network connection are required after downloading the project.

## Deploy to GitHub Pages

1. Push this entire directory to the `main` branch of a GitHub repository.
2. Open `Settings → Pages`.
3. Select `GitHub Actions` as the publishing source.
4. The included workflow deploys the `site/` directory.

## Live demo sequence

1. Select **PI** and play the run.
2. Show that the integral term removes persistent error but can create overshoot.
3. Select **PID**. The default changes only `Kd` from `0` to `6`.
4. Open the **PI / PID Compare** page and play both runs together.
5. Use the MP4 files in `site/assets/` only as presentation fallback.

## Important scope note

This is a one-axis Roll teaching model for explaining P, I, and D. It is not the official six-degree-of-freedom competition simulator and its teaching score is not a competition score.

Default control limits displayed in the UI:

- TVC: ±15°
- TVC slew: 60°/s
- Roll: ±10 N·m
- Roll torque slew: 20 N·m/s
