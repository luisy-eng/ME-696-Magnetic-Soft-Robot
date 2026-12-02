# ME 696 — Step 4C Flexible Sheet Patch

## Install

1. Stop the running simulator (`Ctrl+C` in Terminal).
2. Back up the current simulator source, if desired:

   ```bash
   cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
   cp web3d/index.html web3d/index_step4b_backup.html
   cp web3d/server.py web3d/server_step4b_backup.py
   ```

3. Unzip the patch from Downloads **into the root of the existing repository**:

   ```bash
   unzip -o ~/Downloads/ME696_Step4C_Flexible_Sheet_Patch.zip -d .
   ```

4. Start the app:

   ```bash
   source .venv/bin/activate  # if your Python venv exists and is not active
   python3 -m web3d.server
   ```

5. Open `http://127.0.0.1:8765` and hard refresh (`Cmd+Shift+R`).
6. In Controls > Study select **Flexible-sheet obstacle · Step 4C**. Press Run simulation. Use 2D view if WebGL is unavailable.

## Verify

```bash
python3 -m pytest -q tests/test_web3d.py tests/test_obstacle.py tests/test_soft_obstacle.py
```

The reference settings should produce changing end-to-end length and a conditional obstacle crossing; setting Lift gradient to zero should block complete clearance. Do not interpret the values as experimental predictions or fields achievable with the provided servos/magnet.

## Patch contents

- `simulator/models/soft_obstacle.py` — new 16-link overdamped flexible sheet model
- `web3d/server.py` — adds `study_mode=soft_obstacle` API path and parameter bounds
- `web3d/index.html` — new selectable Step 4C mode, bend field slider, plots, data export; maintains Step 2F, Step 4B, Basic/Advanced sidebar and day/night modes
- `tests/test_soft_obstacle.py` — seven new numerical/regression tests
- `docs/STEP_4C_FLEXIBLE_SHEET.md` — equations, assumptions, limitations and numerical sensitivity
- `preview/step4c_flexible_snapshots.png`, `preview/shape_changes_vs_frozen.png` — computed examples

No changes to `simulator/models/coupled_rolling.py` or the printed actuator STL designs.

**Note:** Graphical rendering could not be browser-verified in the testing environment due to a local-address browser block. Python API calls, numerical tests, and JavaScript syntax checks were performed. If the UI is cached, force refresh.
