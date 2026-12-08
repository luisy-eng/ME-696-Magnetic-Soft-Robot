# ME696 Obstacle Traversal v0.7 — Geometry and Motion Audit

Purpose: save full node coordinates for every v0.6-style accepted equilibrium pose, then distinguish contact, deformation, forward COM travel, top proximity, and complete geometrical passage beyond the step.

The new solver preserves the v0.6 energy, prescribed support candidate search, constraint sampling, and step adaptation. It only adds coordinate logging and changes the output names to v07. It requires the project's existing v0.4 and v0.5 Python scripts, the `contact_equilibrium_v08` model module, and v0.5's accepted seed geometry. It does not overwrite the baseline or earlier version files.

From `~/Documents/ME696_Final_Project`:

```bash
unzip -o ~/Downloads/ME696_Obstacle_Geometry_Audit_v07.zip

python3 04_Obstacle_Traversal/model/obstacle_geometry_logging_v07.py \
  --baseline 02_Modeling/results/v21_full_cycle_geometry.csv \
  --model-dir 02_Modeling/model \
  --seed-geometry 04_Obstacle_Traversal/results/v05_fine_test/v05_node_geometry.csv \
  --seed-angle 164.75 \
  --out 04_Obstacle_Traversal/results/v07_geometry \
  --figures 04_Obstacle_Traversal/figures/v07_geometry \
  --end-angle 180 \
  --initial-step-deg 0.05 \
  --min-step-deg 0.00625 \
  --maxiter 800 \
  --max-candidates 20 \
  --max-total-attempts 400 \
  --try-alternate-supports

python3 04_Obstacle_Traversal/model/analyze_obstacle_geometry_v07.py \
  --geometry 04_Obstacle_Traversal/results/v07_geometry/v07_node_geometry.csv \
  --out 04_Obstacle_Traversal/results/v07_geometry \
  --figures 04_Obstacle_Traversal/figures/v07_geometry

open 04_Obstacle_Traversal/figures/v07_geometry/v07_geometry_and_motion.png
cat 04_Obstacle_Traversal/results/v07_geometry/v07_motion_summary.json
```

Outputs:
- `v07_node_geometry.csv`: all accepted pose node coordinates; 13 rows per pose for the 12-segment model.
- `v07_contact_event_path.csv`, `v07_attempt_log.csv`, `v07_summary.json`: continuation history.
- `v07_motion_metrics.csv`: COM, x-extents, height, rear clearance, candidate face proximity, support.
- `v07_motion_summary.json`: motion and crossing screen.
- `v07_geometry_and_motion.png`, `v07_height_vs_obstacle.png`: quantitative figures.

Interpretation: accepted optimizer states can switch prescribed supports. A finite sampled, small-jump trajectory is not a continuous contact-force-certified climb. Full crossing requires *entire strip* past x=2.35 mm (with thickness allowance), not just zero obstacle gap. The analysis does not infer normal forces, friction, stability, continuous inter-angle collision freedom, or experimentally confirmed behavior. If you change the obstacle height or location in the solver, pass matching `--step-left-mm`, `--step-width-mm` and `--step-height-mm` to the analysis script.
