# v0.2 — Magnet X-offset height feasibility (diagnostic, NOT traversal)

This read-only extension re-solves local 12-segment magnetoelastic equilibria at selected magnet angles with magnet X offsets while holding the original active material anchor fixed in world X and at floor height. Ground nonpenetration is imposed. No elevated obstacle is imposed: therefore no wall force, top support or obstacle contact/transfer is modeled, and it does not satisfy the simulated traversal requirement.

Run from project root:

```sh
python3 04_Obstacle_Traversal/model/obstacle_offset_height_v02.py \
  --baseline 02_Modeling/results/v21_full_cycle_geometry.csv \
  --model-dir 02_Modeling/model \
  --out 04_Obstacle_Traversal/results \
  --offsets-mm -2 -1 0 1 2 \
  --angles 130 150 170 180 190 200
```

Requires numpy, scipy, pandas and matplotlib installed. Uses original v0.8 physical energy function, with nominal E=84500 Pa, M=62000 A/m, thickness=185um, magnet center Z=-41.02mm, density=1800kg/m^3 and 12 segments. Inherits original v0.21 anchor indices, positions, and magnet-angle indexing. Change X offset only; no independent sliding/rolling or obstacle geometry. This is a local branch feasibility study, not a validated actuation trajectory.

In packaged test, 29/30 local solves succeeded and none met 1.85mm height; the highest solved upper-surface value was 1.7619 mm. This test provides NO evidence of successful traversal. To satisfy the rubric, implement rigid step contact, contact-mode transitions, and a continuous, nonpenetrating trajectory that gets the entire robot over the obstacle.
