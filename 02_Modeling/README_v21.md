# ME 696 — v0.21 Conditional Full-Cycle Geometry Reconstruction

This **does not change physics**, infer missing positions from node numbers, or validate rolling. It reruns the original v0.13 equilibria for 90–326°, reproduces the v0.16 prescribed sliding/release mode, and solves successive fixed-anchor branches through the node 10→9 transition. It then joins the separately generated, **independent v0.20 geometry CSV** from 378.853516° to 450°.

The two sections **must agree at their common 10→9 transfer**; otherwise the script aborts without declaring a full-cycle displacement. Outputs are new v0.21 filenames; all earlier scripts and CSVs are preserved.

## Install

From `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v21_Full_Cycle_Reconstruction.zip
```

## Run

Requires the earlier Python scripts v0.8–v0.20 and `results/v20_geometry_states.csv` from the verified v0.20 run:

```bash
python3 model/full_cycle_reconstruction_v21.py \
  --tail-csv results/v20_geometry_states.csv \
  | tee results/v21_full_cycle_log.txt
```

This is a sizable **sequential re-solve** of the early 90–378.85° history; it is not just CSV interpolation. Monitor STAGE messages for progress. On a slow system, each stage can be computationally intensive.

Outputs on success:

- `results/v21_full_cycle_geometry.csv` — 13 node coordinates, COM, contact anchor, provenance, and floor clearance for every reconstructed accepted state.
- `results/v21_early_events.csv` — reconstructed release/transfer event angles and geometry jumps (other early v0.13 event angles are available in archived v0.13 logs).
- `results/v21_full_cycle_summary.csv` — full-cycle candidate COM displacement, seam verification, number of states, and angular sampling gap.

Plot using existing v0.20 analyzer:

```bash
python3 model/analyze_geometry_v20.py \
  --input results/v21_full_cycle_geometry.csv \
  --output results/v21_full_cycle_summary.png
```

**Warnings:** The COM is the average of straight-segment midpoints assuming uniform linear mass distribution. The 90–450° net displacement is a candidate produced by a path assembled from different *prescribed* modes—not a validated motion trajectory. The sliding friction law is assumed rather than solved in a simultaneous complementarity model. The model is discretized, can miss sub-segment contact/collisions, and its assumed coefficients have not been calibrated. No experimental comparison is claimed.
