# ME696 v0.20 — Geometry and COM export (modeling phase)

**Purpose:** Export complete 13-node world-space shapes, center of mass (uniform linear density), and anchor metadata for the **v0.19 automatic-transfer segment**. Do not confuse a 90°–450° magnet-angle sweep with physically validated locomotion.

**Important coverage limitation:** This is an instrumented copy of the v0.19 continuation, which starts from the captured 378.5°/379° reference bracket, makes the candidate 10→9 transfer at ~378.85°, and continues to the requested end. It **cannot** reconstruct the preceding 90°–378.85° path from v0.19's existing state CSV. Accordingly, the exported COM delta **is not the full 360°-cycle net displacement**. Earlier models must be instrumented to create that history, including the prescribed slip mode and detachments. Do not interpolate missing history.

This version duplicates the v0.19 physics code, changes output names to `v20_*` so it does not overwrite prior results, and inserts a geometry logger. It does not modify contact equations or certify rolling.

## Install

From `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v20_Trajectory_Export.zip
```

Dependencies: all source modules required by v0.19, plus NumPy and Matplotlib.

## Run and plot

```bash
python3 model/trajectory_geometry_export_v20.py --end-deg 450 --step-deg 1 | tee results/v20_450_log.txt
python3 model/analyze_geometry_v20.py --input results/v20_geometry_states.csv --output results/v20_geometry_summary.png
```

## Outputs

* `results/v20_geometry_states.csv`: every sampled state and transfer, all 13 x/z centerline coordinates (mm) and 12 orientation angles (radians); rows include rejected candidates marked `accepted=False`.
* `results/v20_interval_summary.csv`: COM difference between first/last **accepted** export states (never the missing full revolution).
* `results/v20_auto_transfer_states.csv`, `results/v20_auto_transfer_events.csv`: v0.19-style audit outputs under new names.
* `results/v20_geometry_summary.png`: exported-interval COM displacement relative to first saved state.
* `results/v20_sample_shapes.png`: sample world-frame centerline plots.

**Next modeling task:** Export and stitch *earlier* branches from the initial orientation to ~378.85°; independently audit slip kinematics, friction, and geometry. Reconstructing only the final interval is deliberately not called 'one cycle of robot motion.'
