# ME696 v0.24 — Read-only Friction and Locomotion Audit

This uses the accepted 428-state `v21_full_cycle_geometry.csv` (90–450°) **without modifying any equilibrium solver or prior results**. The saved trajectory is a **conditional, prescribed contact-mode history**, not validated rolling.

## Installation

From `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v24_Friction_Locomotion_Audit.zip
python3 model/friction_locomotion_audit_v24.py \
  --input results/v21_full_cycle_geometry.csv \
  --output-dir results/v24_friction \
  | tee results/v24_friction_log.txt
```

Outputs: `v24_motion_intervals.csv`, `v24_force_audit.csv`, `v24_mu_refit.csv`.

## Local reproducibility test (baseline)

- 428 accepted states, 90–450°. Net COM X change **+4.172159 mm**.
- Interval-wise COM X change, classified by destination phase:
  - fixed-anchor equilibrium intervals **+3.932687 mm** (384 sampled increments)
  - internal prescribed node-0 sliding intervals **+0.165155 mm** (26 increments)
  - support-transition/phase-boundary intervals **+0.074317 mm** (17 increments)
- The three categories sum to the full +4.172159 mm; the categorization is **not a decomposition into physical work or friction-generated displacement**. Importantly, an anchor held stationary in X can still have a changing COM as the strip bends.
- During the 26 *internal sliding* intervals, node 0 moves a cumulative **−192.828 µm** in X while the prescribed node-12 support remains nearly stationary; the +0.165155 mm COM change is not node-0 slip displacement.
- Post-fit Coulomb cone residual ≤ 0.01 for 428/428 states at assumed μ=0.35. This is **necessary force feasibility only**, not a physically complete contact solution.
- Sliding signed-force reconstruction: 27/27 positive node-0 normal; 27/27 node-12 tangential requirement within its static cone. Its negative-X slip direction is assumed, not derived from dynamics.
- Re-fitting *same* shapes at μ=0.25 gives 416/428 passing; μ=0.45 and 0.60 each give 428/428. No parameter sweep re-solves new trajectories.

## Important implementation detail

Unwrap the segment angle **along the strip** (`np.unwrap(np.arctan2(dz,dx))`) before reconstructing the elastic energy gradient. Using principal-value angles can introduce artificial jumps by 2π between adjacent elements and produce false enormous residuals. The audited script includes this fix.

## Scope and critical gaps

1. Force cone reconstruction is a post-fit of energy gradients, not jointly coupled to shape, contact complementarity, or sliding kinematics.
2. Friction dissipation, magnetic actuator work and kinetic energy are absent; potential energies alone are not a complete work balance.
3. The existing mechanical model prescribes which node sticks and which slides, so it does **not** predict rolling gait without these mode choices.
4. Only the 12-segment full cycle is available. Mesh and parameter sensitivity in v0.23 are local, not full-cycle validation.
5. 12-state near-thickness flag in v0.22 remains an approximate centerline screen, not finite-thickness contact certification.

**Do not present +4.172159 mm as experimentally verified rolling displacement.** It is a prediction conditional on the specified parameters and contact history. Validation experiments can compare against it while documenting uncertainty.
