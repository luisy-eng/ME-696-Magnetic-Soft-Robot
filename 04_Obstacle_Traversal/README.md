# ME 696 — Magnetic obstacle traversal

## Rubric criterion
**Complete simulated obstacle traversal with obstacle height h >= 10t.** With baseline strip thickness t=0.185 mm, minimum height h=1.850 mm.

## Current status
**NOT YET COMPLETE.** This first version replays the validated *flat-floor* v0.21 trajectory against a hypothetical 1.85 mm step. It is a **collision/height screening test**, not a new physical obstacle-contact solver. Geometric overlap does not represent valid traversal. A new constrained equilibrium with obstacle faces, reaction forces, support/contact transfer, and a demonstrably collision-free path to the far side is required for full credit.

## Run from ME696_Final_Project root
```
python3 04_Obstacle_Traversal/model/obstacle_screen_v01.py \
 --input 02_Modeling/results/v21_full_cycle_geometry.csv \
 --out 04_Obstacle_Traversal/results \
 --figures 04_Obstacle_Traversal/figures \
 --obstacle-left-mm 2.0 --obstacle-width-mm 0.35 --obstacle-height-mm 1.85
```

Requires numpy and matplotlib (`python3 -m pip install numpy matplotlib`). The input remains read-only; no files inside `02_Modeling` are altered. CSV and summary JSON preserve reproducible screening data. The PNG is a figure, not evidence of obstacle traversal.

## Next model implementation (required)
1. Extend the contact gap to a floor plus rectangle top and vertical walls, handling corners and finite thickness.
2. Solve constrained quasi-static magnetoelastic equilibria with reaction forces and friction at floor/step contacts, allowing support transfers; evaluate branches under continuous actuation.
3. Detect a complete start-to-far-side traversal; reject penetrations, discontinuous jumps, and unsupported contacts. Record event and energy/force diagnostics.
4. Save representative snapshots, CSV of geometries, and a figure or animation proving a collision-free crossing of h>=1.85 mm.

This module intentionally does not invent success or imply that the flat-floor model has traversed a 10t obstacle.
