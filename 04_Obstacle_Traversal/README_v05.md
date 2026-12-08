# ME 696 obstacle traversal — v0.5 adaptive continuation

This version addresses v0.4 stopping at 170° by using a 1° angular mesh, warm-starting the magnetoelastic equilibrium from the most recent accepted pose, and retrying failed increments at half angular spacing down to 0.25°. It preserves all earlier files, using the existing `obstacle_support_transition_v04.py` as its constraint/energy interface.

## Install

From `~/Documents/ME696_Final_Project`:

```sh
unzip -o ~/Downloads/ME696_Obstacle_Adaptive_Continuation_v05.zip
```

## Run

```sh
python3 04_Obstacle_Traversal/model/obstacle_adaptive_continuation_v05.py \
  --baseline 02_Modeling/results/v21_full_cycle_geometry.csv \
  --model-dir 02_Modeling/model \
  --out 04_Obstacle_Traversal/results \
  --figures 04_Obstacle_Traversal/figures
```

## Examine

```sh
cat 04_Obstacle_Traversal/results/v05_summary.json
open 04_Obstacle_Traversal/figures/v05_adaptive_path.png
```

Saved CSVs: `v05_accepted_path.csv` for each accepted configuration, `v05_attempt_log.csv` for failures/adaptive retries, and `v05_node_geometry.csv` for all centerline node coordinates.

**Methodological limitations:** This is not a complete obstacle traversal or frictional-contact simulation. Supports are prescribed candidates, not derived from contact reactions; unmodeled static friction and contact transfer may invalidate trajectories. Continuous motion between discrete angles is not certified. Successful local convergence does not demonstrate crossing. The script always sets `complete_traversal=false` until a separate full-crossing certification is implemented.

Original model (v0.24), v0.3, and v0.4 are not modified. User should verify the run on Mac using original source and model data.
