# ME 696 Step 4A — Add interactive 3D viewer to EXISTING project

This add-on does **not overwrite your simulation models or main project README**. It expects your existing GitHub project to already include the completed Steps 2A–2F.

## Installation on Mac

1. Extract `ME696_Step4A_Repo_Addon.zip` into the **root of your existing** `ME696-Magnetic-Soft-Robot` repository.
2. From Terminal in the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r STEP_4A_REQUIREMENTS.txt
python3 -m web3d.server
```

If your existing environment is already configured for Steps 2A–2F, activate it rather than creating a new environment; then run `python -m web3d.server`.

3. Open http://127.0.0.1:8765 in your browser, adjust inputs, and click **Run numerical model**. Drag the 3D scene to rotate it; use Play and the time slider; toggle field vectors, magnetization arrows, and obstacle geometry.
4. Stop with **Ctrl+C**.

If startup reports `ModuleNotFoundError: simulator.models.coupled_rolling` or `contact_rolling`, your repository is missing the previously generated Step 2D–2F model. Use the **FULL package** instead or restore those model files to your repository.

## Reproducibility, notes and limitations

This is a **localhost-only** interactive simulator until deployed on a public host. It uses the existing Step 2F quasi-static deformation/rolling model, not an animation-only script. The original model is planar, uncalibrated, uses a cube point dipole and an approximate no-slip rolling relation. The viewer's amber obstacle has height `h >= 10t`, but its interaction with the robot is **not** calculated and no traversing outcome should be claimed. Real physical data comparison and a model refinement remain future project steps.

See the `web3d/` source for the browser UI and API implementation. The offline Plotly library is bundled. `tests/test_web3d.py` performs basic numerical output and invariant checks.

Git commit after checking files:

```bash
git add web3d/ tests/test_web3d.py STEP_4A_README.md STEP_4A_REQUIREMENTS.txt preview/step4a_model_preview.png
git commit -m "Add Step 4A interactive 3D simulator"
git push
```
