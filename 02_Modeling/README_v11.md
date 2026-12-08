# ME696 v0.11 — Multi-contact Coulomb force feasibility

## Purpose

Inspect the prescribed node-7 anchored branch of the corrected v0.8 model after the previously identified 8→7 transition (101.808594°). At each angle, fit the **full-coordinate generalized force balance** using normal and tangential reactions at **each** geometrically active floor node. Each fitted contact force is constrained by **N_i ≥ 0** and **|T_i| ≤ μ N_i**, with assumed μ = 0.35.

The calculation uses nonnegative least squares on the two edge rays of each planar Coulomb cone:

- `a_i ≥ 0, b_i ≥ 0`
- `N_i = a_i + b_i`
- `T_i = μ(a_i − b_i)`

This guarantees the per-node friction bounds for the returned force coefficients. The force-fit residual reports whether those candidate contact forces balance the **unconstrained full-coordinate energy gradient**, subject to the geometry obtained from the fixed-anchor model.

## Installation

Extract the ZIP in the user's `02_Modeling` root, preserving the `model/` directory. It installs only `model/multicontact_friction_v11.py` and `README_v11.md`. The **corrected** `model/contact_equilibrium_v08.py` must already be present; its `floor()` constraints must exclude the identically-zero anchor inequality.

## Run

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
python3 model/multicontact_friction_v11.py \
  --end-deg 145 --step-deg 0.5 --mu 0.35 \
  | tee results/v11_terminal_log.txt
```

Output: `results/v11_multicontact_friction.csv`. Fields include per-node normal/tangential micro-newtons, active node IDs, a comparison to the older anchored reaction fit, and the new Coulomb-cone force-fit residual.

## Interpretation and limitations

- A **small residual and per-node force-cone feasibility** show only that a set of *instantaneous* candidate reactions exists for this prescribed configuration. They do **not** demonstrate that both nodes can stick during motion, or that the body follows the prescribed branch.
- This script **does not** impose tangential contact kinematics (`dx_i = 0` during sticking at each active contact) or solve stick/slip transitions, contact complementarity with the deformation variables, lift-off dynamics, hysteresis, impact, or self-contact geometry.
- The angular transition `101.808594°`, static friction `μ=0.35`, density `1800 kg/m³`, and 12-segment discretization are benchmark assumptions, not calibrated measurements.
- Floor contact is a discrete node test using the configurable `--contact-tol-um` (default 0.25 µm); the result can change with contact tolerance and spatial resolution.
- Reconstructed multipliers can be non-unique; **individual** force allocations are not necessarily measurable or uniquely determined, even if the residual is near zero.
- A residual below `--residual-tol` (default 0.01) is a diagnostic acceptance threshold, not proof of physical feasibility or numerical error in measured units.
- The `reference_x`/world position of the anchored model is not a validated rolling displacement.

The next model should solve coupled geometry and contact forces with **normal complementarity** and **explicit tangential stick/slip kinematics**, then compare predicted motion with experiment.
