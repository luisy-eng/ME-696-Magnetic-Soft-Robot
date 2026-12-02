# ME 696 Step 4D — Installation and use

This is an **additive patch** for your existing `ME-696-Magnetic-Soft-Robot` project. **Step 2F, Step 4B, Step 4C and all previous choices remain available.** The patch replaces only `web3d/server.py` and `web3d/index.html`, adds `simulator/models/n52_inertial.py`, a test module, and documentation/preview files.

## Install on Mac

1. Stop the Python server in Terminal using **Control+C**.
2. Download `ME696_Step4D_N52_Inertial_Patch.zip` to `~/Downloads/`.
3. In Terminal:

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
cp web3d/index.html web3d/index_before_step4d.html
cp web3d/server.py web3d/server_before_step4d.py
unzip -o ~/Downloads/ME696_Step4D_N52_Inertial_Patch.zip -d .
python3 -m web3d.server
```

4. Open **http://127.0.0.1:8765** and refresh with **Cmd+Shift+R**.
5. Open **Controls → Study → N52 cube + inertia · Step 4D**. This mode starts at +360° over 8 s and 60 mm center separation. Press **Run simulation** if you change any settings.
6. Try **Full apparatus**, **2D / 3D**, or **Export simulation CSV**. The robot close-up is intentionally zoomed; the full-apparatus view shows the physical magnet below the sheet.

**Important:** The continuous-rotation servo is speed-controlled; the simulated angular trajectory is an assumption and cannot be inferred from PWM values without measurement. All sheet parameters are not yet calibrated.

## Tests

```bash
python3 -m pytest -q tests/test_n52_inertial.py tests/test_soft_obstacle.py tests/test_obstacle.py tests/test_web3d.py
```

The simulator starts in the existing flat rolling mode, not Step 4D. The new source introduces only the 19.05 mm N52 cube at fixed location: **no independent lift gradient pulse**. Obstacle study is a simulation-only task.

## Troubleshooting

- If the chart appears blank: switch to **2D view** and hard-refresh. 2D uses Plotly's SVG rendering, not WebGL.
- If `ModuleNotFoundError`: ensure you're in the project root and your virtual environment is activated.
- If old controls remain: stop/restart the local Python server, then hard-refresh.
- A no-crossing outcome is **not a software failure**. It is the numerical model's current conditional result.
- Be cautious interpreting displacement: at 8 s the contact-sensitive path is not sufficiently time-step converged.

## Save to GitHub (optional)

```bash
git add web3d/ simulator/models/n52_inertial.py tests/test_n52_inertial.py docs/STEP_4D_N52_INERTIAL.md preview/step4d_*
git commit -m "Add hardware-constrained finite N52 inertial sheet study"
git push
```
