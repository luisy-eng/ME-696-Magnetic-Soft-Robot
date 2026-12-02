# ME 696 — Step 4B obstacle simulation add-on

This add-on targets the **existing Step 4A / v0.4 simulator**. It does not include or replace `simulator/models/coupled_rolling.py` or your other Step 2A–2F source files.

Files in this patch:

- `web3d/index.html` — preserves v0.4 sidebar and themes; adds a mode selector, hypothetical gradient controls, crossing/failure results, trajectory charts, and mode-specific field/obstacle visualizations.
- `web3d/server.py` — adds validated `study_mode` and gradients to the existing HTTP API, dispatching Step 4B without changing the default Step 2F solver.
- `simulator/models/obstacle_exploration.py` — numerical translation, force and sampled collision solver.
- `tests/test_obstacle.py` — nine tests; together with existing six tests, fifteen pass.
- `docs/STEP_4B_OBSTACLE_STUDY.md` — full modeling assumptions, governing equations, feasibility and limitations.
- `preview/` — rendered trajectory snapshots and MP4 from numerical frames.

## Installation

Stop your simulator (`Ctrl+C` in the terminal), then:

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
cp web3d/index.html web3d/index_v04_backup.html
cp web3d/server.py web3d/server_v04_backup.py
unzip -o ~/Downloads/ME696_Step4B_Obstacle_Patch.zip -d .
python3 -m web3d.server
```

Open `http://127.0.0.1:8765` and hard-refresh (`Cmd + Shift + R`). In Controls choose **Obstacle traversal · Step 4B**.

If an older server is still running on port 8765, stop it before starting this version, or use `python3 -m web3d.server --port 8766` and open `http://127.0.0.1:8766`.

**Scientific status:** Sim-only virtual programmable gradient, not achievable by directly commanding the supplied N52 cube and servos, not experimentally calibrated. Do not submit as physical actuator prediction or as evidence of physically demonstrated jumping.
