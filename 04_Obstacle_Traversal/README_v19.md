# ME 696 — v1.9 self-contact-equilibrated magnetic strip

This independent, versioned update extends v1.8 without modifying previous scripts. It starts from the v1.6 saved harmonic −90° geometry, re-solves initial equilibrium **with** finite-thickness penalty self-contact, and tests an optional phenomenological nonlinear hinge stiffening term.

## Core model

* 12 inextensible rigid segments with distributed mass, inertia, magnetization, and ground contacts.
* Self-contact penalty between nonadjacent centerline capsules, included in the **equilibrium energy AND dynamic forces**.
* Geometrically exact *kinematics* for large rotations, NOT a calibrated nonlinear elastic continuum. Optional dimensionless coefficient `h` changes hinge potential from `1/2 k Δθ²` to `1/2 k Δθ² + 1/4 k h Δθ⁴`; corresponding hinge moment is `k(Δθ+hΔθ³)`.
* Per-case ground impulse, self-overlap and maximum outer-fiber bending strain proxies, and whole-strip flight criterion inherited from v1.8.
* Baseline `h=0` is an unchanged constitutive law for an apples-to-apples v1.8 comparison.

## Tested results

**Baseline h=0, 2 ms, dt=8 µs**: old −90° equilibrium was already self-contact-free, so re-equilibration did not change the pose appreciably (maximum node displacement ~3e-15 mm). Initial strain proxy ~27.12% (fails assumed 15% screen). No-switch remained grounded, rapid switch exhibited a *numerically detected* airborne interval, peak strain ~57.96%, maximum self-overlap ~0.007785 mm. Servo-rate case remained grounded. No obstacle was simulated.

**Sensitivity h=1, 1.2 ms, dt=8 µs**: equilibrium re-solves to ~20.10% initial strain with node displacement ~0.285 mm compared to prior equilibrium; rapid-switch peak strain ~30.09% and numerical flight, no self-overlap during **this shorter window**. These two simulations have different duration, so direct peak comparisons beyond 1.2 ms are invalid. The hardening coefficient is an arbitrary sweep variable, not fitted to the robot's material. Neither case passes the 15% strain screen.

For trustworthy reporting, check `v19_summary.json`; **do not say physically verified jumping or obstacle crossing**. The link hinge model remains incompatible with large actual material strains, magnetization is assumed, and measured servo actuation is too slow for the hypothetical switch.

## On Mac

```bash
cd ~/Documents/ME696_Final_Project
unzip -o ~/Downloads/ME696_Contact_Equilibrium_v19.zip
python3 04_Obstacle_Traversal/model/test_segmented_contact_v19.py
python3 04_Obstacle_Traversal/model/segmented_contact_equilibrium_v19.py \
  --out 04_Obstacle_Traversal/results/v19_contact_equilibrium \
  --figures 04_Obstacle_Traversal/figures/v19_contact_equilibrium
open 04_Obstacle_Traversal/figures/v19_contact_equilibrium/v19_equilibrium_and_response.png
```

A separate sensitivity experiment:

```bash
python3 04_Obstacle_Traversal/model/segmented_contact_equilibrium_v19.py \
  --hardening 1 --duration 0.0012 \
  --out 04_Obstacle_Traversal/results/v19_hardening_sensitivity \
  --figures 04_Obstacle_Traversal/figures/v19_hardening_sensitivity
```

The project also needs the previous versioned model sources and geometry CSV. This ZIP includes the source dependencies required to run v1.9 and a copy of the geometry CSV, but does not alter earlier versions. Requires Python 3, NumPy, SciPy, Matplotlib.

## Important limitations

1. Contact equilibrium minimizes an idealized conservative potential with fixed node-0 x (global static friction check); dynamic contact still uses friction regularization and an approximate global stiction condition.
2. The self-contact model is a finite-stiffness penalty, not exact complementarity, and neighboring i,i+2 links can be falsely flagged under tight curvature.
3. The bending strain formula is a kinematic proxy; nonlinear hinge stiffening does **not** repair constitutive invalidity or establish a true hyperelastic law.
4. An airborne interval needs validated forces, geometry, and physical actuation before it can be claimed as a real jump.
5. **No obstacle geometry, no complete 1.85 mm crossing, and no empirical validation**.
