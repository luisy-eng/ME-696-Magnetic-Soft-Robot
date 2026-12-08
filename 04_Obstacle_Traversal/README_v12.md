# ME696 v1.2 — Twelve-segment dynamics foundation

## Status

**Verified numerical foundation; NOT a magnetic jump or obstacle traversal simulation.**

This is a new model and new output directory. Existing v0.x obstacle and v1.0/v1.1 jump files are untouched. It replaces the uniform-curvature representation with 12 independent rigid-link orientations and 11 elastic hinges, plus two free translational degrees of freedom (14 generalized DOFs). All 13 node coordinates follow from the link lengths and joint angles, so the strip is exactly inextensible within floating-point precision.

This is a *dynamic* model: it solves all 14 generalized accelerations together each integration step. It **does not** advance one node at a time or treat each angle as independent static equilibrium.

### Equations

For q = [x_0,z_0,theta_0,...,theta_11], the link midpoint positions p_i(q) give Jacobians J_i. The mass matrix and inertial term are

- M(q) = sum_i m_link J_i^T J_i + I_link diag(0,0,1,...,1)
- inertial convective force = -sum_i m_link J_i^T (dot J_i dot q)
- U_bend = (EI/2 l) sum_{i=0}^{10} (theta_{i+1}-theta_i)^2
- U_grav = sum_i m_link g z_i

Then M(q) qddot = - inertial convective contributions - grad(U_bend) - grad(U_grav) + Q_contact (when enabled).

**v1.2 does not contain a magnetic term.** This is deliberate: magnetic force calculation, measured magnetization distribution, and permanent-magnet field geometry are part of the next stage. The floor law is a *sampled, penalized* one-sided exploratory contact proxy, not fully resolved Coulomb complementarity or exact finite-thickness collision.

### Model parameters and provenance

- Nominal strip dimensions: L=3.7 mm, w=1.5 mm, t=0.185 mm (paper reference geometry; actual specimen not verified).
- N=12, segment length 0.308333 mm.
- E=84.5 kPa, density=1800 kg/m^3: **model assumptions**, not measurements; selected to match the later modeling study nominal values.
- EI=6.68777890625e-11 N m^2. Total mass=1.84815e-6 kg.
- Contact stiffness=200 N/m, damping=0.003 N*s/m, friction coefficient=0.35: **exploratory settings only**.

### Install and run on Mac

From the root of `~/Documents/ME696_Final_Project` after unzipping:

```bash
python3 -m pip install numpy scipy matplotlib
python3 04_Obstacle_Traversal/model/test_segmented_dynamics_v12.py
python3 04_Obstacle_Traversal/model/segmented_dynamics_v12.py \
  --out 04_Obstacle_Traversal/results/v12_verify \
  --figures 04_Obstacle_Traversal/figures/v12_verify
open 04_Obstacle_Traversal/figures/v12_verify/v12_bending_verification.png
```

If your existing Python environment already runs SciPy, skip installing dependencies. `python3 -m pip` is bound to the actual `python3` interpreter.

### Verified tests

1. Length of each segment unchanged for arbitrary joint angles.
2. Analytic midpoint Jacobians and convective acceleration checked against central finite differences.
3. Symmetric positive-definite configuration-dependent 14x14 mass matrix.
4. Analytical elastic energy gradient matches finite differences.
5. Free fall of straight rod gives -9.80665 m/s^2 without spurious angular acceleration.
6. Conservation of horizontal COM momentum in absence of external forces.
7. Sampled floor force is zero without contact, positive in compression, not adhesive.
8. Short-time undamped bending energy conserved to small numerical error.

A successful test is **not** evidence of a successful magnetic jump.

### Next phase (v1.3) acceptance criteria

- Distributed segment magnetization and spatial N52 field energy/forces, with force/torque finite-difference checks.
- Equilibrium on floor with actual contact reaction and minimal penetration.
- No-field-switch control vs actuation test; distinguish true takeoff from initial relaxation.
- Resolve separation, positive COM velocity, ground impulse, friction bounds, time step / stiffness convergence.
- Only then attempt v1.4 full-strip passage over 1.85 mm obstacle.
