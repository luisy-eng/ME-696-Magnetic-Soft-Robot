# ME 696 — v1.3 Distributed Magnetic Forces on 12-Link Dynamics

**Status:** Core magnetic force law verified; 0.2 ms free-space dynamic demonstration performed. **NOT a jumping or obstacle-traversal result.**

This version builds directly on the verified v1.2 mechanics and adds independent tangent-aligned magnetic dipoles at the centers of all 12 rigid links. Generalized magnetic forces are calculated from the gradient of the **same** magnetic potential energy evaluated in the dynamics. The external rotating cube magnet is approximated as a point dipole below the robot plane. SI units throughout.

## Files
- `model/_segmented_dynamics_v12_reference.py`: frozen copy of v1.2 code (avoids changing installed v1.2).
- `model/segmented_magnetic_v13.py`: magnetic field and spatial gradients, energy-consistent generalized forces and RK4 integrator, short demonstration.
- `model/test_segmented_magnetic_v13.py`: independent numerical verification tests.
- `results/v13_magnetic/`: 0.2 ms numerical response CSV/JSON.
- `figures/v13_magnetic/v13_magnetic_response.png`: short transient comparison.
- `results/v13_convergence/`: timestep refinement results (5e-7 vs 2.5e-7 seconds).

## Install and run (project root)
```bash
cd ~/Documents/ME696_Final_Project
unzip -o ~/Downloads/ME696_Segmented_Magnetic_Actuation_v13.zip
python3 04_Obstacle_Traversal/model/test_segmented_magnetic_v13.py
python3 04_Obstacle_Traversal/model/segmented_magnetic_v13.py \
  --out 04_Obstacle_Traversal/results/v13_magnetic \
  --figures 04_Obstacle_Traversal/figures/v13_magnetic
open 04_Obstacle_Traversal/figures/v13_magnetic/v13_magnetic_response.png
```

## Model and physical provenance

Coordinates `q=[x0,z0,theta0,...,theta11]`, exactly 12 links of length 3.7/12 mm and 13 nodes. Each segment has mass and rotational inertia, each adjacent pair is connected by a linear torsional spring with EI/l stiffness.

For link i with tangent `t_i` and center `r_i`, assumed permanent magnetic moment is `m_i = (M V/12) t_i`. The magnetic potential and force are:

```
U_mag(q,t) = -sum_i m_i(q) dot B(r_i(q),t)
Q_mag = -partial U_mag / partial q
```

The point-dipole field includes its **spatial gradient**, so this captures both forces from field gradients and torques from segment orientation. `Q_mag` is evaluated analytically using the v1.2 midpoint Jacobians. `M=62 kA/m`, `E=84.5 kPa`, density `1800 kg/m^3`, magnet center depth `41.02 mm` are modeled **assumptions**, not measurements of the built sample. Cube magnet dipole moment `7.9 A m²` is approximate. The real embedded magnetic-domain pattern has not been characterized.

The `rapid_switch` rotates the applied dipole direction by 162 degrees over an **assumed 1 ms**; this is a hypothetical study, **not physically supported by the INJORA servo**. The rate-screen uses 14.742 RPM from the 5-revolution timing, not a rotor encoder. The 0.2 ms window does not capture an actual servo rotation or a full field switch.

## Verification outcomes
- Magnetic potential analytic generalized force vs central differences: maximum relative error ~1.1e-10.
- Dipole field analytic spatial gradient vs differences: maximum absolute error ~4.1e-11 T/m.
- Zero-magnetization gives exactly zero magnetic generalized forces.
- Link-length error after magnetic integration ~4e-19 m.
- Halving RK4 timestep (0.5 to 0.25 microseconds) changes the short-time COM displacements by less than 1e-12 mm for the examined conditions.

## Interpretation and unfinished items

**The three plotted trajectories are free-space dynamic tests with no floor or obstacle contact, no static pre-equilibration and a deliberately chosen initial shape.** Their positive/negative COM motion must **not** be described as locomotion or jumping, and height cannot be compared to the 1.85 mm obstacle threshold as a traversal result. The floor penalty law inherited from v1.2 is available in code, but impact/contact dynamics are **not yet validated**.

Next step for a physically meaningful jump: solve a contact-supported initial equilibrium including horizontal static friction, tune and converge floor impact/contact laws, verify positive contact impulse and a finite zero-contact flight interval, then evaluate full-strip collision against a 1.85 mm step. Without these, complete traversal remains **not demonstrated**.
