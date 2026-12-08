# ME 696 — v1.8 finite-thickness self-contact diagnostics

## Status

**Exploratory numerical model, NOT a physical jump certification and NOT a successful obstacle traversal.**

v1.8 adds forces from a nonadjacent rigid-segment capsule penalty potential to the existing v1.7 12-link dynamics. Previous versions v1.2–v1.7 remain unchanged. Adds a *chosen* strain screening threshold (default 0.15); does **not** implement a validated large-strain constitutive law or measured failure threshold.

## Requirements

- Existing v1.2–v1.7 modules installed in `04_Obstacle_Traversal/model/` and v1.6 geometry CSV.
- Python3 with `numpy`, `scipy`, `matplotlib`.

## Commands (from the project root)

```bash
python3 04_Obstacle_Traversal/model/test_segmented_selfcontact_v18.py
python3 04_Obstacle_Traversal/model/segmented_selfcontact_v18.py \
  --out 04_Obstacle_Traversal/results/v18_selfcontact \
  --figures 04_Obstacle_Traversal/figures/v18_selfcontact
open 04_Obstacle_Traversal/figures/v18_selfcontact/v18_selfcontact_diagnostics.png
```

For a coarser timestep comparison:

```bash
python3 04_Obstacle_Traversal/model/segmented_selfcontact_v18.py \
  --dt 8e-6 \
  --out 04_Obstacle_Traversal/results/v18_convergence \
  --figures 04_Obstacle_Traversal/figures/v18_convergence
```

## Results from included runs

Harmonic -90 degrees, hypothetical 1 ms field switch, 2 ms integration:

| Metric | v1.7 (no self-contact force, 4us) | v1.8 (self-contact, 4us) | v1.8 (self-contact, 8us) |
|---|---:|---:|---:|
| Rapid switch peak strain proxy | 0.6670 | 0.57984 | 0.57956 |
| Largest self-overlap | v1.7 clearance proxy -0.18495 mm | 0.007835 mm | 0.007785 mm |
| Rapid switch COM z increase | 0.021082 mm | 0.021484 mm | 0.021599 mm |
| First airborne sample | 0.692 ms | 0.692 ms | 0.696 ms |

**Important**: v1.7 clearance proxy and v1.8 contact overlap are based on the same capsule distance concept but the earlier audit reported slightly different failure effects. Contact penalty limits but does not eliminate interpenetration. v1.8 includes only 4us and 8us completed runs; 2us full-resolution run was not completed. The 2ms interval truncates flight: the airborne interval is not a complete flight trajectory.

## Modeling assumptions and limitations

1. Capsule force is computed between centerline segments separated by at least one link. Neighboring connections are excluded; pairs i and i+2 may cause overconservative contact at sharply bent joints.
2. Contact potential is `0.5 * self_kn * max(thickness-distance,0)**2`; its generalized force is derived using closest-point Jacobians. Damping opposes normal closing speed. Stiffness and damping are not calibrated.
3. Rigid inextensible centerlines with linear EI hinges **do not** provide validated large-strain nonlinear elasticity. Reported `strain_proxy` is an approximate outer-fiber bend measure, not a material failure prediction.
4. v1.6 equilibria are used as the initial shape so v1.7/v1.8 can be compared; no self-contact-rebalanced initial state is certified.
5. The v1.7 global horizontal stiction and penalty ground-contact approximation are retained.
6. The harmonic magnetization, magnet strength, Young's modulus, friction and stiffness are assumed; current servo cannot reproduce the hypothetical 1 ms field switch.
7. No obstacle is included. No 1.85 mm traversal demonstration. Positive flight intervals indicate a model-defined detached state, not a real robot jump.

## Next engineering step

Measure/calibrate the material's hyperelastic bending response and magnetization, resolve finite-thickness self-contact robustly with continuous collision detection or a higher-fidelity formulation, and solve a contact-consistent equilibrium. Only then assess jump and 10t obstacle traversal.
