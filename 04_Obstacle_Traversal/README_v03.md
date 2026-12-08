# ME 696 — v0.3 Obstacle-Aware Local Equilibrium (screen, not completed traversal)

## Purpose
This adds a **rigid step obstacle** to the preexisting 12-segment, 2D, quasi-static strip energy solver. It does **not** overwrite the original flat-ground model. The obstacle is at x = 2.00–2.35 mm and has height 1.85 mm = 10 × nominal 0.185 mm strip thickness.

## Requirements
Python packages: `numpy`, `scipy`, `matplotlib`. Existing files from the cleaned `02_Modeling/model` and `02_Modeling/results/v21_full_cycle_geometry.csv` are required.

## Run from project root

```bash
cd ~/Documents/ME696_Final_Project
python3 04_Obstacle_Traversal/model/obstacle_contact_v03.py \
  --baseline 02_Modeling/results/v21_full_cycle_geometry.csv \
  --model-dir 02_Modeling/model \
  --out 04_Obstacle_Traversal/results \
  --figures 04_Obstacle_Traversal/figures
open 04_Obstacle_Traversal/figures/v03_obstacle_local_poses.png
```

To test a different angle subset: `--angles 160 170 180 190 200`.

## Physics and numerical method
- Inextensible 12-segment centerline. Elastic bending + nonuniform magnetostatic dipole field + gravity use the existing `contact_equilibrium_v08.total_energy` and `magnetic_strip.Parameters` functions.
- Each local equilibrium is independently solved with SLSQP using the **flat-ground reconstructed state** as initial guess.
- The same baseline anchor material index and horizontal location are prescribed for every test angle; the anchored node remains at floor elevation. This is a *prescribed mode*, not a contact transfer prediction.
- Adds two unilateral geometric constraints on 4 subdivisions of every centerline segment: floor `z >= t/2`; rounded obstacle exclusion `signed_distance_to_box >= t/2`. Distances are scaled to mm for optimization.
- Constrained-solve acceptance requires optimizer success, minimum floor gap >= -0.00005 mm and minimum obstacle gap >= -0.00005 mm (50 nm); all returned clearances are for the sampled centerline, not exact finite-thickness strip geometry.

## Reproduced output (9 angles, v0.3 default)
5/9 local constrained poses accepted, 4/9 failed (170°, 190°, 220°, 260°). This is **not** proof of failed physical climbing; fixed support indices may preclude physical contact transfers. The accepted solutions at 296° and 320° describe poses already beyond the obstacle according to the prescribed baseline anchor sequence; connecting them to pre-obstacle solutions is **not** established. No physically admissible continuous obstacle crossing has been demonstrated.

## Deliverables
- `results/v03_obstacle_equilibria.csv`: angle, prescribed anchor, baseline collision, solver status, floor/obstacle clearance.
- `results/v03_obstacle_summary.json`: rubric threshold and limitations.
- `figures/v03_obstacle_local_poses.png`: accepted independent shapes and step (not a trajectory).

## Remaining work for the rubric's 20 points
A **complete simulated obstacle traversal** requires a continuous obstacle-contact trajectory, physically justified support transfers (floor -> vertical face -> upper platform), consistent force/friction constraints, no penetration between samples, and the entire strip crossing beyond x = 2.35 mm. This v0.3 work is an intermediate, honest feasibility test, **not** full completion. Avoid claiming that independent poses constitute a traversal.
