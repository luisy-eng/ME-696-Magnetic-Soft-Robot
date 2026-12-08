# ME696 v0.6 — obstacle first-contact event diagnostic

**Purpose:** Reuse the last accepted local shape from the user's actual v0.5 fine test (164.75 degrees), and test whether the *same equilibrium branch* survives finer angular steps. Optional alternate support candidates are diagnostics, not a physical contact-transfer law.

## Install

From `~/Documents/ME696_Final_Project`:

```bash
unzip -o ~/Downloads/ME696_Obstacle_Contact_Event_v06.zip
```

## Run (fastest diagnostic; recommended first)

```bash
python3 04_Obstacle_Traversal/model/obstacle_contact_event_v06.py \
  --baseline 02_Modeling/results/v21_full_cycle_geometry.csv \
  --model-dir 02_Modeling/model \
  --seed-geometry 04_Obstacle_Traversal/results/v05_fine_test/v05_node_geometry.csv \
  --seed-angle 164.75 \
  --out 04_Obstacle_Traversal/results/v06_event \
  --figures 04_Obstacle_Traversal/figures/v06_event \
  --end-angle 166 \
  --initial-step-deg 0.05 \
  --min-step-deg 0.00625
```

This requires SciPy, NumPy and Matplotlib already installed in the Python environment. The model depends on existing `obstacle_support_transition_v04.py`, `obstacle_adaptive_continuation_v05.py` and your `02_Modeling/model` sources.

For diagnostic alternative supports only, add `--try-alternate-supports`. It may run much more slowly.

## Files

- `results/v06_event/v06_contact_event_path.csv`: accepted local poses and proximity gaps
- `results/v06_event/v06_attempt_log.csv`: failed and accepted solver attempts
- `results/v06_event/v06_summary.json`: progress, failure, caveats
- `figures/v06_event/v06_contact_event.png`: angle vs sampled clearance

## Reading the output

- **PASS**: local optimizer converged and passed the sampled geometric/continuity gates for one step, using the model's prescribed support.
- **RETRY**: either optimization failed, violated the current sampled nonpenetration constraints, or exceeded the displacement gate; halve angle step.
- **Near contact**: clearance <= 0.005 mm. This is *not* proof of a positive normal force or wall-to-top transition.
- **No traversal claim**: even full success across the requested angle range would not establish a complete obstacle crossing or Coulomb friction feasibility.

## Validation

Python syntax passed; seed loader and collision diagnostics tested; one end-to-end smoke test (mock baseline pose) ran and correctly recorded a failed solver attempt. **The complete solver run starting from the user's v0.5 accepted pose has not been executed in this environment**. Actual outcomes must come from the Mac run.

## Model limitations

This is not a fully coupled unilateral-contact/friction solver. The support is prescribed and fixed within the branch; alternate supports can be searched, but physical transfer conditions are not derived. The finite-thickness strip is approximated by a circular segment-thickness proxy, and collision checks are sampled in space/time. OptimizeResult success alone is not a physical contact certification.
