# ME696 v0.23 — Local spatial/parameter re-solves and early-phase angular sensitivity

**No original model source or archived output is modified.** This is a diagnostic package. The governing contact mechanics are still conditional, not validated rolling. Requires NumPy and SciPy.

## Install in the existing model directory

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
unzip -o ~/Downloads/ME696_v23_Convergence_Sensitivity.zip
```

## A. Locally re-solve the 257–268° proximity region

```bash
python3 model/local_convergence_v23.py \
  --input results/v21_full_cycle_geometry.csv \
  --angles 260 262 264 \
  --meshes 12 24 \
  --output-dir results/v23_local \
  | tee results/v23_local_log.txt
```

Saves `results/v23_local/v23_local_resolves.csv`. Re-solves actual constrained equilibrium at each angle. The default 12 and 24 segment meshes align the support station exactly at material fraction 1/12 (node 1 and node 2 respectively). Other counts such as 8/16 change the support station, and **must not be interpreted as pure mesh convergence**. Each parameter perturbation ±10% separately re-solves the 12-segment anchored state, rather than recomputing the whole rolling/contact sequence. The fixed anchor world X is prescribed, so results show **local conditional geometry sensitivity**, not sensitivity of net full-cycle locomotion.

The clearance screen uses a nonlocal *material index separation* representing at least three base-mesh segments. This is a heuristic centerline screening rule and **not a finite-thickness collision certificate**. Local changes in curvature/end contact may alter it significantly.

## B. Independently re-solve the early branch with smaller angular steps

```bash
python3 model/angular_convergence_v23.py \
  --baseline results/v21_full_cycle_geometry.csv \
  --tail results/v20_geometry_states.csv \
  --step-deg 0.5 \
  --output-dir results/v23_angular_05 \
  | tee results/v23_angular_driver_log.txt
```

The script copies the model code into an **isolated folder** under the output directory, executes the original v0.21 script with `--early-step-deg 0.5`, and compares COM at common angles. It preserves all prior CSVs. If the finer solver does not complete, it reports failure instead of claiming convergence. Only v0.13's 90°–326° stage has its step changed; the sliding stage and the independent v0.20 tail **retain original sampling**. Do not describe this as full-cycle angular-step convergence.

## Interpretation

- A converged local 12-vs-24 result is *one* supporting datum for spatial refinement at a prescribed support condition, not an independent re-run of every support-transfer event.
- Differences under ±10% Young modulus and magnetization perturbations quantify **local shape sensitivity**, not uncertainty bars on the reported +4.172159 mm full-cycle prediction.
- Friction coefficient µ=0.35 remains an assumption. Earlier v0.13 sweeps test feasibility, but not full-cycle friction sensitivity.
- Report unsupported findings as **not tested**, rather than implying validation.
