# ME 696 -- Dynamic Magnetic Takeoff Model v1.0

**Scope:** Independent, versioned research prototype. Uses the actual project-scale 3.7 x 1.5 x 0.185 mm magnetized strip, the nominal N52 cube, a fixed 41.02 mm magnet-center distance, and a 1.850 mm = 10t step. Replaces v0.9's assumed takeoff speed/angle/efficiency with *computed dynamics* under **assumed** material magnetization, damping, and contact laws. Does **not** overwrite v0.7, v0.8, v0.9, or v0.24.

## Run from the project root

```bash
cd ~/Documents/ME696_Final_Project
python3 -m pip install numpy scipy matplotlib
python3 04_Obstacle_Traversal/model/test_jump_v10.py
python3 04_Obstacle_Traversal/model/jump_force_contact_v10.py \
  --out 04_Obstacle_Traversal/results/v10_dynamic \
  --figures 04_Obstacle_Traversal/figures/v10_dynamic
open 04_Obstacle_Traversal/figures/v10_dynamic/hypothetical_rapid_switch/poses.png
cat 04_Obstacle_Traversal/results/v10_dynamic/v10_comparison.json
```

Default is a 30 ms transient with 10 us integration steps; one rapid 162-degree field change over a **hypothetical** 5 ms, plus an initial 30 ms window of the actual 14.742 RPM servo, which turns only about 2.65 degrees in that interval. The 5 ms switch is **not** claimed achievable by the current INJORA servo. For a quick reproducibility test: append `--duration-ms 8 --case rapid` and separate output folders.

## Dynamics / governing quantities

1. Reduced generalized coordinates `q=(x_COM, z_COM, phi, alpha)`, with `alpha` the uniform-curvature total turning angle and `phi` rigid orientation. The material centerline is an exact inextensible circular arc of length 3.7 mm, sampled at 25 points.
2. Mass `rho Lwt` and bending rigidity `EI=Ewt^3/12`. Elastic potential `U_b = EI(alpha-alpha_rest)^2/(2L)`; elastic generalized force `-EI(alpha-alpha_rest)/L`.
3. A spatially distributed **assumed** magnetization direction `phi + alpha*u + beta0 + beta_winding*u`. Each material segment carries dipole moment `M dV` and experiences `m x B` torque and the finite-difference gradient of `m dot B` force from a rotating cubic-magnet **dipole approximation**. The magnet is fixed in X/Z in this model; an idealized ramp of its dipole axis drives the system. No launch speed, direction, or energy-conversion coefficient is prescribed.
4. The **configuration-dependent 4 x 4 generalized mass matrix** comes from the centerline Jacobians of its 25 material samples; geometric inertia (`Jdot*qdot`) is included. Integrated using semi-implicit Euler.
5. Normal floor/step forces are generated from Kelvin-Voigt contact, `N=max(0,k penetration - c normal_velocity)` and projected through the centerline Jacobians. Tangential contact uses a smoothed Coulomb surrogate `Ft=-mu N tanh(vt/vslip)`. Mechanical impulse is integrated from the computed normal force history; it is **not imposed**.
6. Body clearance uses circular radius `t/2` around sampled centerline points, not a true continuous finite-thickness surface or rigorous CCD.

## Experimental/material parameter provenance

- Dimensions, `E=84.5 kPa`, `M=62 kA/m`, `density=1800 kg/m^3` and 41.02 mm center gap are **nominal baseline assumptions**, not direct measurements of this specimen.
- The **spatial magnetization winding of -360 degrees**, 45 degree phase, and natural/rest curvature of 0 degrees are **illustrative, unmeasured**, and can change the predicted impulse dramatically.
- Contact stiffness (30 N/m), contact dashpot (0.015 Ns/m), smoothing scale (0.002 m/s), friction coefficient (0.35), angular damping (2e-9 Nms/rad), and initial curl (250 degrees) are **unmeasured model choices**. User can vary the contact stiffness/damping, initial curvature, magnetization winding, magnetization phase, and magnetic rotation profile using CLI flags.
- Initial curled shape is **not pre-equilibrated** under the initial field, so early detachment may be an initialization artifact. A `first_airborne_candidate` is *not* equivalent to a ground-impact-driven jump.
- Spatial variation of dipole B is included, but cube magnet is approximated by a dipole. At a distance comparable to the cube side this approximation is not exact.

## Expected model screening and the 20-point rubric

For the default nominal illustrative parameters, both cases integrate numerically but **neither completes the obstacle crossing**. The moving strip remains behind the obstacle in the 20 ms verified test, and peak penalty penetration can exceed 20 micrometers, so even local contact is not a high-fidelity contact certificate. A purely geometric conditional crossing from v0.9 is **not** a magnetic takeoff demonstration. The rubric remains **unfulfilled** until the entire strip crosses at h>=10t with verified magnetic actuation, credible contact mechanics, convergence and quantitative material/hardware calibration.

**The main result is a reproducible 4-DOF force/impact numerical model with torque-driven motion**, not a successful obstacle jump. It identifies exactly which parameters and mechanisms must be verified.

## Unit tests and convergence

`test_jump_v10.py` checks strip mass, EI, 10t ratio, centerline length, geometry derivatives, field falloff, and obstacle contact direction. An 8 ms rapid-switch comparison at 5 us vs 10 us produced maximum COM Z of 0.965417 vs 0.965960 mm (difference 0.00054 mm); peak contact penetration differs <0.00001 mm. This indicates short-window timestep repeatability, not model validation or mesh independence. Re-run with:

```bash
python3 04_Obstacle_Traversal/model/jump_force_contact_v10.py --case rapid \
 --duration-ms 8 --dt-us 5 --out 04_Obstacle_Traversal/results/v10_dt5 \
 --figures 04_Obstacle_Traversal/figures/v10_dt5
python3 04_Obstacle_Traversal/model/jump_force_contact_v10.py --case rapid \
 --duration-ms 8 --dt-us 10 --out 04_Obstacle_Traversal/results/v10_dt10 \
 --figures 04_Obstacle_Traversal/figures/v10_dt10
```

## Literature

Wenqi Hu, Guo Zhan Lum, Mastrangeli et al., *Small-scale soft-bodied robot with multimodal locomotion*, Nature 554, 81-85 (2018); supplementary **S4A (162-degree fast direction change and ground strike)** and **S4B Eq. S4.1 (magnetic work, bending energy, frictional losses, kinetic energy)**. Their uniform Helmholtz coil field at 16.5 mT and magnetization pattern are **not equivalent** to this project’s N52 rotating permanent magnet, and their 13.5 ms is time until ground contact, **not** a documented actuator-switch period.

## Suggested next scientific improvement

Measure/precompute `M(s)` and `B(x,z,theta)` for the actual hardware; relax uniform curvature into an N-link Kirchhoff/Cosserat rod; initialize via static equilibrium; use complementarity or converged compliant contact rather than an arbitrary spring; investigate time integration with energy balance and mesh convergence; compare high-frame-rate jump/impact video under a rapid, verified actuation waveform.
