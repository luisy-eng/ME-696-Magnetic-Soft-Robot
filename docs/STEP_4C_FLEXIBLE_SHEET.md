# ME 696 — Step 4C: Flexible-sheet obstacle exploration

## What changed

Step 4B translated a single frozen relaxed shape. Step 4C instead evolves a 16-link, planar, inextensible sheet by updating **all 16 segment angles**, together with the position of the sheet's center. The material-frame magnetic moment of every segment is recalculated as it bends. Gravity, virtual magnetic gradient forces, an independent virtual rotating uniform bending field, and sampled penalty contacts with the floor/obstacle are resolved by an overdamped implicit update.

**This is a computational exploration and a research prototype.** It is NOT a validated FEM simulation, experimentally calibrated physical prediction, or an actuator-feasible control sequence. In particular, the supplied N52 cube and three servos cannot independently command the hypothetical field gradient and rotating uniform field used here.

## State, assumptions, and governing equations

- Position/orientation state: `q = [x_c, z_c, theta_1, ..., theta_16]`, where thetas are **absolute** planar link angles. Each segment's length is exactly `ds = L/16`; the solver constructs the centerline by accumulating link direction vectors. `L = 3.7 mm`, `w = 1.5 mm`, default `t = 0.185 mm` are nominal literature-reference values, NOT measurements of our sample.
- Bending stiffness `EI = E w t^3 / 12` (rectangular cross section). Discrete elastic energy:

  `U_bend = (EI/(2 ds)) * sum_{i=1}^{15} (theta_{i+1}-theta_i)^2`.

- One-cycle programmed **hypothesis**, not confirmed sample data: `beta_i = 2π(i+0.5)/16 + phase`, with `m_i = M w t ds [cos(theta_i+beta_i), sin(theta_i+beta_i)]` in units A·m².
- Local hypothetical magnetic field at each segment midpoint:

  `B(r,t) = B_uniform(t) + G(t) (r-r_center)` where `G = [[a,b],[b,-a]]`, so the gradient tensor is symmetric and trace-free, consistent with the local curl-free and divergence-free conditions. `G` is feedback-oriented using the **previous** net magnetic moment to produce the requested virtual lift/travel force direction. It is a virtual programmable-coil command, not the field of our real cube magnet. The uniform field rotates during the 0.85 s drive interval; it induces bending torque without contributing a gradient force.
- Distributed moment loading: `tau_i = m_ix B_iz - m_iz B_ix`. The local gradient force on link `i` is `F_i = G^T m_i`. Both the link torque and the centerline-position derivative of the magnetic work enter the generalized angle balance.
- Gravity: `U_g = Σ_j (rho*w*t*ds)_j * g * z_j`, with half lumped mass at endpoints. The density `rho = 1500 kg/m^3` is an **illustrative** value.
- Sampled contact: each segment has 4 interpolation points, plus the last node. Each sample has a sheet-thickness radius; floor and box penetration are penalized by `U_contact = (1/2) k_n Σ gap^2` with assumed `k_n=5 N/m`. The local contact normal is selected from prior position / nearest face. A small penetration remains permitted by the penalty (unlike strict nonpenetration). The optional tangential contact drag is approximate, not a Coulomb friction solve. Obstacle spans `x = 3.10–4.45 mm`, default `h = 1.85 mm = 10t`.
- Overdamped implicit time stepping (not inertial dynamics): at each time increment, minimize the bending, magnetic, gravity, and contact potential plus viscous penalties:

  `q_(k+1) = argmin_q { U(q, t) - F_virtual(t)·(r_c-r_c,old) + [c_trans/(2 dt)]|r_c-r_c,old|^2 + [c_ang/(2 dt)]Σ_i(theta_i-theta_i,old)^2 + U_tangential_drag }`.

  Default translational viscous coefficient is `1.3e-3 N*s/m`, angular viscous coefficient `3e-10 N*m*s/rad`, both **assumed**. No accelerations/mass inertia are integrated. The optimizer uses analytic gradients and an L-BFGS-B local minimization; a few frames can reach the iteration limit, reported in `optimizer_not_converged_frames`.

This is a predictive *conditional reduced-order dynamics*, **not a prerecorded animation**. Its real-world accuracy is unknown without calibrating magnetization, E, damping, contact, and actuator field.

## Default illustrative sequence

- Duration `2.0 s`; virtual lift gradient `4.5 T/m` active during first `0.18 s`; virtual travel gradient `1.4 T/m` active until `0.85 s`; rotating uniform bending field amplitude `4.0 mT` active until `0.85 s` with ramps.
- Default nominal sample `E=100 kPa`, `M=60 kA/m`, `t=0.185 mm`, phase `0°`.
- The initial shape is the Step 2F equilibrium corresponding to the chosen permanent-magnet distance. Subsequent actuation is the **hypothetical independent magnetic field** (a source switch), not the actual N52 servo motion.

### Example outputs from current Python model (uncalibrated)

| Case | Crossing | Predicted travel | Deformation range |
|---|---|---:|---:|
| Default: lift 4.5 T/m, travel 1.4 T/m, bend 4 mT | YES (conditional) | 14.18 mm | end-to-end 2.88–3.70 mm |
| No lift: lift 0, travel 1.4 T/m, bend 4 mT | NO | ≈2.04 mm | changes shape, contacts step |
| No magnetic input at all (lift=travel=bend=0) | NO | ≈0.00 mm | relaxes from initial magnetically bent pose |

The default model's max sampled contact penetration was ≈0.0027 mm; zero-lift had ≈0.0078 mm. These are *finite penalty model* metrics and cannot be interpreted as physical contact accuracy. Initial curvature energy can relax even without an applied field.

### Numerical sensitivity

For the default settings: 81, 121, and 241 implicit updates over 2 s respectively yielded about 14.41, 14.18, and 13.85 mm displacement. All predict conditional crossing; shape extension ranges are similar. Predicted peak height differs at finer steps, so the solver is not fully time-step converged. The default interactive mode uses 121 steps to balance speed and resolution. The `solve_flexible_study` function accepts `flexible_frames` from 61 to 241 for offline time-step studies; this diagnostic is not exposed in the main UI.

## UI and tests

Use **Controls → Study → Flexible-sheet obstacle · Step 4C**. Three virtual controls are available: Lift gradient, Travel gradient, and Rotating bend field. Change fields and click **Run simulation**. Watch the 3D view or use **2D view** on machines without WebGL. Scrub the time slider to observe shape changes; inspect end-to-end length and export CSV (including `max_joint_deg`, `bend_field_mt`, and contact state). Switch to **Rigid-sheet obstacle · Step 4B** to see why the old simulation looked rigid.

From project root:

```bash
python3 -m pytest -q tests/test_web3d.py tests/test_obstacle.py tests/test_soft_obstacle.py
```

These tests check inextensible links, shape evolution, default conditional crossing, zero-lift wall blocking, no-drive/no-travel, the bend-field parameter, and regression of Step 4B and Step 2F. Passing tests demonstrates internal code behavior, **not measured physical accuracy**.

## Work remaining before graduate-level claims

1. Obtain the actual sheet magnetization pattern and material values from Hu et al. supplementary material or independent measurements.
2. Replace virtual feedback field with one calculated from achievable magnets/coils and coil-current or servo limits.
3. Refine compliant contact, self-contact, surface friction, air/liquid drag, and body inertia if needed.
4. Conduct spatial/temporal discretization and optimizer-convergence checks; report uncertainty and failures.
5. Compare numerical shape/position/rolling data to physical images under matching real magnet-actuation conditions. Do not treat the virtual-field obstacle mode as a calibrated model of the provided apparatus.

Source: ME 696 Fall 2026 Final Project Description §4.1 and the project's prior Step 2F/4B source code. The specific Step 4C parameters and virtual field program are project modeling assumptions, not measurements or claims from Hu et al. (2018).
