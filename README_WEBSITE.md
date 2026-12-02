# ME 696 — Magnetic Soft Robot Project Website (v1.0)

**Built from the existing Python Step 2F–4D numerical solver and Step 4E literature-provenance patch.** This is a working application, not a replacement animation.

## Launch on your Mac

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
source .venv/bin/activate             # if you have it
python3 -m pip install -r requirements.txt
python3 -m web3d.server
```

Open: **http://127.0.0.1:8765/** (project website). Full simulator: **http://127.0.0.1:8765/simulator**. Stop with `Ctrl+C`. The simulation includes its 2D fallback for browsers without WebGL.

## Install this ZIP into your existing repo

Stop the old server; back up `web3d/server.py` (this patch modifies routes but does not change the numerical equations). Extract the add-on ZIP in the repository root. Restart the Python server and refresh with `Cmd+Shift+R`.

## Contents / source provenance

- `site/`: new responsive, optional-night-mode research website with all five required sections, actual hardware photograph, explicitly labeled computed motion and a data-import comparison panel.
- `web3d/index.html`, `plotly.min.js`: existing full interactive simulator retained, linked and embedded via `/simulator`.
- `web3d/server.py`: preserves `/api/simulate` and `/api/health`, adds website and asset routes.
- `site/assets/model-prediction.csv`: original Step 4D numerical reference, **not experimental data**.
- `site/data/measurements-template.csv`: empty template. Browser-side measured CSV (columns `time_s`, `x_mm`) comparison with model runs locally without uploading the user's data to the server.
- Actuator CAD v0.2 files referenced as **unverified prototypes**.
- `render.yaml`: deployment scaffold for a publicly reachable Python hosting service, if available.

## What needs user action before submission

1. Replace **"Add name before publishing"** in `site/index.html` with the team member's name(s), and add any final team contributions.
2. Complete a safe hardware assembly; replace the tentative status and preliminary photograph with a real assembled system.
3. Record and add genuine sheet-deformation and rolling videos and their experimental settings.
4. Add at least three matched experiment/model comparisons, numeric errors, and a quantified baseline-versus-refinement evaluation. The built-in CSV comparison panel only compares against the nominal 60 mm, +360°, 8 s Step 4D case; it does **not** independently demonstrate improvement.
5. Validate Hu et al. Supplementary Information details, especially the actual magnetization programming process and parameters. The paper's reference geometry is cited; Young's modulus and magnetization amplitude are assumptions.
6. Expand the AI use/reflection with selected prompts and explicit verification steps.
7. Test the deployed URL on a second computer/phone before including it on the slides/report. **Localhost is not a public site.**

## Publishing the working Python simulation

The site requires a Python backend for **live simulation**, so GitHub Pages alone is insufficient. Use a Python web host, for example Render:

1. Commit the project folder with `render.yaml` and `requirements.txt` to GitHub.
2. Connect the GitHub repository to Render, using the supplied Render Blueprint or create a Python web service with `pip install -r requirements.txt` and `python -m web3d.server --host 0.0.0.0 --no-browser`.
3. Test `/api/health`, `/simulator`, and the embedded simulator. Free hosting plans may impose limits or sleep, and long numerical runs can take substantial CPU time.
4. No service is deployed automatically by this package.

**Scientific limitations:** The hardware-constrained Step 4D baseline has numerical time-step sensitivity, and no experiments have been calibrated. Step 4C uses hypothetical programmable field gradients; its obstacle success must not be presented as achieved with our N52 cube hardware.
