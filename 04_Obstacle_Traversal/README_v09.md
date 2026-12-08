# ME 696 — v0.9 reduced-order dynamic jumping feasibility model

**Scope: conditional jump-energy and finite-strip ballistic crossing, not a validated magnetically actuated obstacle traversal.** Versioned addition; it does not overwrite v0.1–v0.8, v0.24 quasi-static modeling, or the website.

## Run in project root

```bash
cd ~/Documents/ME696_Final_Project
python3 04_Obstacle_Traversal/model/jump_energy_ballistic_v09.py \
 --out 04_Obstacle_Traversal/results/v09_jump \
 --figures 04_Obstacle_Traversal/figures/v09_jump
python3 04_Obstacle_Traversal/model/plot_jump_v09.py \
 --results 04_Obstacle_Traversal/results/v09_jump \
 --figures 04_Obstacle_Traversal/figures/v09_jump
python3 04_Obstacle_Traversal/model/test_jump_v09.py
open 04_Obstacle_Traversal/figures/v09_jump/v09_conditional_jump.gif
```

Requires `numpy`, `matplotlib`, and Pillow (normally installed as part of matplotlib). All data generated in the v09 output dirs.

## Model hierarchy and paper connection

Hu, Lum, Mastrangeli & Sitti, *Small-scale soft-bodied robot with multimodal locomotion*, Nature 554, 81–85 (2018), and Supplementary Section S4. **S4A: directional jump uses a nominal step change of field direction by 162 degrees. The robot's ends strike the ground around 13.5 ms after the change; this is NOT a measured field switching time.** S4B, Eq. S4.1: magnetic work minus change in bending strain energy and losses feeds kinetic energy. Its straight-jump energy-to-height result is optimistic and does not model impact direction. The paper uses electromagnetic coils capable of abrupt field-direction changes. Our INJORA system continuously rotates a permanent N52 magnet instead.

We implement a **reduced-order energy screen**:

- Total mass `m = rho * L*w*t`.
- Flexural rigidity `EI = E*w*t^3/12`, and `U_C = EI*L/(2*R^2)` for constant-curvature C shaped strip.
- Magnetic dipole far-field approximation for the **cube magnet field magnitude**, `B = (mu0/(4*pi)) 2m_cube/d^3`, `m_cube ~ Br*side^3/mu0` with `Br=1.45 T` ASSUMED. Axial field is an estimate and not a measurement.
- Magnetic work **proxy/upper bound** `W_m = 2*M*V*B*C`, with `C=0.20` an assumed magnetization/field coupling (not identified from the user's actual spatial magnetization map).
- Assumed elastic-release fraction `r=0.15` multiplies stored bending energy. `K_trans = eta*(W_m + r U_C)*f_rate` with `eta=0.20` an assumed conversion efficiency incorporating losses, rotational kinetic energy and nontranslational modes. This is **NOT a solved ground impulse**.
- Optional phenomenological rate factor `f_rate=1/(1+(tau_switch/tau_char)^2)`, `tau_char=sqrt(m*L^3/EI)`. This function is **not derived from the Hu paper nor calibrated** and cannot prove the actual servo cannot jump. It simply exposes sensitivity to slow actuation.
- Ballistic equations after assumed takeoff: `x=x0+v0*cos(alpha)*time`, `z=z0+v0*sin(alpha)*time - g*time^2/2`. C shape is held rigid during flight. Segment-points sampled 9x per segment and a circular-radius `t/2` finite-thickness proxy screen collision against a 0.35-mm-wide, 1.85-mm-tall obstacle. This is a post-takeoff free-flight model; no launch-phase mechanics.
- To count as **conditional geometric crossing**, the trailing tip plus thickness has to pass the obstacle's far edge before ground impact or obstacle contact.

## Nominal input values

| Parameter | Value | Origin / status |
|---|---:|---|
| L, w, t | 3.7 mm, 1.5 mm, 0.185 mm | Existing project nominal values |
| E | 84,500 Pa | Prior model assumed value |
| M | 62,000 A/m | Prior model assumed value; pattern unknown |
| density | 1800 kg/m3 | Prior model assumed value |
| gap to cube center | 41.02 mm | Prior model geometry; unverified end-to-end |
| obstacle height | 1.85 mm | Rubric h>=10t |
| obstacle width | 0.35 mm | Simulation choice |
| N52 remanence | 1.45 T | Approximation, not measurement |
| fast field step | 5 ms | Hypothetical illustrative value, **not** specified by paper nor achievable with documented servo |
| actual 162-degree rotation at 14.742 RPM | 1.8315 s | Calculated from user's one-off five-revolution test |
| conversion efficiency `eta` | 0.20 | Assumed, not calibrated |
| launch angle | 82 degrees | Selected in feasibility study; **not dynamically predicted** |

## Outputs and interpretation

`results/v09_jump/v09_comparison.json`, `rapid_field_switch_conditional_trace.csv`, `actual_servo_rate_screen_trace.csv`, `sensitivity.csv` and time-step results; PNG/GIF in `figures/v09_jump`.

The rapid-step demonstration can clear the 1.85 mm obstacle **conditional on the assumed 20% energy conversion, 82-degree launch, preserved C-shape, and hypothetical fast field switching**. This does NOT show that the specified physical N52 continuous-rotation servo will launch the strip or produce those velocities. The actual servo rate under the uncalibrated rate attenuation fails the crossing screen.

## Missing for a predictive jump simulation / full-credit claim

1. Characterize the strip's **spatial remanent magnetization vector** and measured elastic response, mass and damping.
2. Measure the magnet field at the robot vs angle and X/Y offset (not a far-field axial estimate only).
3. Implement coupled flexible-body inertia, magnetoelastic torques, contact normals/impulses and friction; calculate launch impulse and direction rather than assume efficiency and angle.
4. Validate a fast actuation protocol. The present servo does not produce the step input used in Hu et al.
5. Recheck full-thickness contact via continuous collision and assess profile stability in flight; compare against a measured jump trajectory.

**Rubric claim:** `h=10t` obstacle geometrically crossed in a *conditional ballistic scenario*. **Not demonstrated:** realistic magnetic-energy/impulse-driven traversal for the current hardware. Distinguish these in the report.
