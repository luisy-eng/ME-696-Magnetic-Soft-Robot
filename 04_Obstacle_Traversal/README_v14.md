# ME 696 — v1.4 grounded, segmented magnetic dynamics

This package **adds** `segmented_ground_takeoff_v14.py` and tests to the verified v1.2/v1.3 12-link model. It does not modify older versions. It tests a force-balanced initial pose, 25 contact samples (13 nodes + 12 segment midpoints), and short dynamics for no switch, hypothetical 1-ms/162° switch, and measured servo rotation. It **does not** claim a jump or successful traversal.

## Requirements and reproduction

Python 3.11+ with `numpy`, `scipy`, `matplotlib`. The scripts expect the following existing v1.3 files in the *same* `04_Obstacle_Traversal/model/` directory: `segmented_magnetic_v13.py` and `_segmented_dynamics_v12_reference.py`.

From the project root:

```bash
python3 04_Obstacle_Traversal/model/test_segmented_ground_v14.py
python3 04_Obstacle_Traversal/model/segmented_ground_takeoff_v14.py \
  --out 04_Obstacle_Traversal/results/v14_ground \
  --figures 04_Obstacle_Traversal/figures/v14_ground
open 04_Obstacle_Traversal/figures/v14_ground/v14_initial_shape.png
open 04_Obstacle_Traversal/figures/v14_ground/v14_ground_response.png
```

Use `--dt 1e-6` for a timestep sensitivity run **with separate output directories**; `--contact-kn` modifies the penalty stiffness (N/m), and `--duration` is in seconds. Avoid treating a single timestep or contact stiffness as validation.

## Numerical model

- Generalized coordinates: `(x0, z0, theta_0,...,theta_11)` (14 DOFs), with 12 exactly inextensible links.
- Magnetic energy from v1.3: `U_mag = -sum(m_i dot B(r_i))`; segment torques and field-gradient forces use the energy derivative.
- Elastic hinges: `U_b = (EI/2 l) sum(theta_{i+1}-theta_i)^2`.
- Static stage: minimizes `U_mag + U_b + U_g + U_contact` with node-0 x fixed to represent a **global stiction constraint**, and polishes stationary residual using least-squares. Contact penalty potential is `0.5 kn sum(max(t/2-z_sample,0)^2)`.
- Dynamic stage: distributed inertia from v1.2, one-sided Kelvin–Voigt normal contact and tangential velocity-regularized friction at 13 nodes + 12 midpoints; a global horizontal stiction hold is activated if the required reaction is within `mu*N`. The global hold is **not** a local complementarity contact/friction law.
- The three cases use the same equilibrated initial state and zero initial velocity. Hypothetical rapid field reversal is **not** the actual INJORA servo waveform.

## Reproduced default results (exploratory, not measured)

- Static scaled gradient norm: `6.20e-12` after polishing.
- Maximum initial penetration: `0.0000536 mm` with `kn=2000 N/m`.
- Starting shape: **almost perfectly straight and upright** (`max hinge angle ~0°`); this is a critical **physical-model mismatch** with the experimentally curled robot and arises from the **assumed uniform tangent-aligned magnetization pattern**. A mathematically balanced upright pose is **not** a validated curled initial condition.
- No-switch case: essentially no numerical COM drift over 0.4 ms.
- Hypothetical rapid field switching: finite deformation, but no positive evidence of a whole-strip airborne interval in this short test.
- Servo-rate case: essentially unchanged over 0.4 ms, consistent with the servo's much slower field rotation.
- Obstacle traversal: **not modeled or demonstrated** in v1.4.

## Acceptance criteria and limitations

The output `v14_summary.json` contains diagnostics for each case. No claim of full jump or traversal is warranted unless a **curled static equilibrium** is first obtained from measured or justified magnetization, whole-strip ground separation emerges with convergent contact mechanics, and an obstacle collision calculation confirms every segment passes the far edge. Penalized contact permits finite penetration; nodes/midpoints are not a continuous capsule-surface certification. Contact forces depend on the uncalibrated `kn`, `cn`, `mu`. Material modulus, density, magnetic moment and magnetization are still assumed.

**Next physical priority:** characterize the robot's magnetization pattern (not necessarily tangent-aligned), its initial curl, and field direction/time history; use those to solve equilibria before seeking jumping parameter sweeps. Do not artificially prescribe a 162° switch as equivalent to measured servo hardware.
