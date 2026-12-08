# ME696 v0.22 — Physical consistency audit (read-only)

## Install

In `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v22_Physical_Consistency_Audit.zip
```

This installs only two new Python scripts under `model/`; it does not overwrite the v0.21 input or prior simulation results.

## Run

```bash
python3 model/physical_consistency_audit_v22.py \
  --input results/v21_full_cycle_geometry.csv \
  --output-dir results \
  | tee results/v22_audit_log.txt

python3 model/plot_consistency_v22.py \
  --input results/v22_consistency_states.csv \
  --output results/v22_consistency_overview.png
```

Outputs `results/v22_consistency_states.csv`, `results/v22_consistency_summary.csv`, and `results/v22_consistency_overview.png`.

## What is measured

* Nonlocal centerline distances and exact 2D straight-segment intersections (segment index separation **at least 3**, same convention as v0.14). For near-neighbor segments, a finite-thickness overlap check needs a different model.
* A **screen** for separation below 185 µm. This is not a rigorous body-body intersection proof because material offset surfaces, finite width, and near-neighbor curvature are omitted.
* World z-floor clearances (centerline floor at 92.5 µm), inextensible segment lengths, COM reconstruction and consecutive shape changes.
* Elastic, dipole magnetic and gravitational potential terms reconstructed with the v0.8 assumptions from node geometry. Assumes E=84,500 Pa, M=62,000 A/m, density=1,800 kg/m³, beta0=45°, N52 Br=1.42 T, cube=19.05 mm, magnet center x=1.85 mm and z=-41.02 mm, 12 segments. These are **not calibrated specimen properties**.

The total potential values are **not** a mechanical energy balance. There is no actuator work, kinetic energy, frictional dissipation, or compliant-contact energy in the supplied geometry CSV.

## Local verification using the supplied v0.21 full-cycle CSV

* 428 states spanning 90°–450°.
* COM ΔX = +4.172159 mm; COM ΔZ = +0.013021 mm.
* No nonlocal centerline intersections in the tested discrete geometry.
* **12 states flagged** below nominal-thickness centerline separation, 257.462891°–268° inclusive. Minimum **183.374 µm** at 262°, pair segment 0–11 (nominal thickness 185 µm; deficit 1.626 µm). **This is an unresolved finite-thickness proximity flag**.
* Maximum corresponding-node step 61.304 µm at 186° (1° angle step), not necessarily a jump.
* Segment length error is at floating-point precision. Reconstructed COM agrees with CSV.

## What v0.22 cannot establish

It cannot certify Coulomb stick/slip and dynamic motion, positive contact reactions between samples, self-contact of physical offset surfaces, mechanical work-energy consistency, mesh convergence, or robustness to uncertain model parameters. These need further modeling work, and physical validation requires controlled measurements under at least three actuation conditions.

The input CSV is **read only**. Run on other v0.21 trajectories with the same schema as appropriate; audit energy assumptions are currently fixed to those used in v0.21, so varying parameters would require updating the calculation too.
