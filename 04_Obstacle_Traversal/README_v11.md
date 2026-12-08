# ME696 v1.1 — Equilibrated magnetic jumping and takeoff audit

**Purpose:** Replace arbitrary initial curled geometry with an equilibrated configuration and test whether magnetic actuation produces lift-off from rest. This is a physics-based reduced-order *diagnostic*, **not a demonstrated 10t obstacle traversal**.

## Numerical methods

- Four generalized coordinates `(COM x, COM z, overall angle, uniform curvature)`; no prescribed takeoff speed or launch direction.
- Elastic bending energy, gravity, distributed magnetization interacting with a distant N52 dipole, position-dependent 4×4 mass matrix, inertia, penalty normal contact, smoothed friction.
- `scipy.optimize.minimize` finds a minimum of magnetic + elastic + gravitational + ground penalty energies for `(z, phi, alpha)` at fixed initial X. The starting position is then relocated so the front edge has a **prescribed 0.2 mm initial gap** to the wall; equilibrium is recomputed.
- X is initially held for equilibrium, while an **independent static-friction force-capacity screen** checks whether the field-induced horizontal force can be supported. Static friction and true complementarity are *not* solved.
- Compare a no-switch control, an **unavailable on current hardware** 5-ms 162° field switch, and a measured-servo-rate command (14.742 RPM). Each is simulated for 20 ms; the servo has barely begun its intended 162° rotation in that interval.
- Finite strip sampled at 25 points; rigid rectangular step height `h=1.850 mm = 10t`, width `0.350 mm`. Crossing means every sampled strip point clears the far edge. Penalty penetration is reported, never concealed.

## Verified default run (5 us timestep, 20 ms)

| Scenario | Peak COM Z (mm) | Sustained no-contact interval (>=0.2 ms) | Worst penetration (mm) | Entire strip crosses? |
|---|---:|---|---:|---|
| No field switch | 0.7311 | None | 0.0444 | No |
| Hypothetical 5 ms switch | 0.8543 | Yes (two windows) | 0.0769 | No |
| Measured servo-rate | 0.7317 | None | 0.0444 | No |

Starting equilibrium vertical acceleration magnitude is < 0.000001 m/s² and each angular acceleration magnitude < 0.003 rad/s². Initial penetration of ~44 µm remains a significant penalty-contact-model limitation. No-switch COM Z drifts minimally and shows no sustained detachment.

**Contact-stiffness/time-step sensitivity:** `kn=100 N/m` (effective sample-averaged penalty coefficient), `cn=0.03`, 15 ms rapid-switch run gives max COM Z **0.851193 mm** at `dt=2.5 us`, versus **0.851241 mm** at `dt=1.25 us`. Worst penetration remains 0.0415–0.0416 mm, so a jump cannot be considered contact-converged even though the flight event is stable in this one numerical comparison.

## Installation

From project root:

```bash
unzip -o ~/Downloads/ME696_Equilibrated_Dynamic_Jump_v11.zip
python3 -m pip install numpy scipy matplotlib
python3 04_Obstacle_Traversal/model/test_jump_v11.py
python3 04_Obstacle_Traversal/model/jump_equilibrated_takeoff_v11.py \
  --out 04_Obstacle_Traversal/results/v11_equilibrated \
  --figures 04_Obstacle_Traversal/figures/v11_equilibrated
open 04_Obstacle_Traversal/figures/v11_equilibrated/hypothetical_rapid_switch/poses.png
```

This v1.1 uses `_v10_reference_v11.py` to freeze its prior force law, without overwriting v1.0. All result files have versioned names.

## What is not supported or verified

1. Real strip magnetization profile, modulus, rate-dependent damping, and friction law have **not been measured**; the original paper's coil-driven fast field switch is **not equivalent** to the slower INJORA continuous-rotation servo beneath the petri dish.
2. The uniform-curvature four-DOF mode cannot capture local end snap/impulsive contact dynamics as accurately as a multi-segment dynamic beam or finite-element model.
3. The penalty-contact model exhibits 20–80 µm penetration; no mesh convergence, contact complementarity, or contact-law calibration is established.
4. Computed lift-off is a candidate for the *assumed* reduced-order model, not experimental jump evidence. No physically validated magnetically actuated 1.85 mm crossing occurs in these runs.
5. A stronger simulated field or larger magnetic impulse must be supported by a physically realizable actuation mechanism and measured magnetic parameters—not arbitrary energy-conversion or launch-velocity knobs.

## Suggested next physical step

Measure actual strip magnetization direction and magnetic field at sample height; determine achievable field slew rate and contact stiffness. Then establish a dynamic beam/contact model with measured constants, and optimize physically achievable time-history of field orientation and magnet X/Y position. **Do not claim the 20-point obstacle traversal on these diagnostics.**
