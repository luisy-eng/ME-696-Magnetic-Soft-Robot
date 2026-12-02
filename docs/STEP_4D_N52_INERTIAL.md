# ME 696 — Step 4D: Rotating N52 magnet and inertial flexible-sheet dynamics

## Executive summary

This study changes the **source of the magnetic field**, not just its rendering. Instead of the independently prescribed lift/travel gradients of Step 4C, Step 4D computes the spatial field/gradient of the project's nominal **19.05 mm (3/4-inch) N52 cube** at each sheet element as the cube rotates. A 16-link articulated sheet evolves under inertia, elastic bending, gravity, distributed magnetic forces and torques, drag, and compliant floor/obstacle contacts.

**The result is an uncalibrated, conditional mathematical model, not an experimentally verified simulation of this particular sheet.** The project explicitly permits compliant-link reduced-order models and dipole-based permanent-magnet fields (Project Description §4.1). We use a finite-cube quadrature approximation instead of the point-dipole limit, but that remains a modeling assumption.

## Field model: finite uniformly magnetized cube

Assume remanence `Br = 1.43 T` (illustrative *lower-end* published N52 grade). The cube has side `a = 0.01905 m`, with uniform magnetization in its local +z direction. As it rotates around the global y-axis, its surface poles change position rigidly. With surface magnetic charge `sigma_m = M · n`, evaluate two faces, each sampled as a 4×4 panel grid. In free space:

`B(r) ≈ μ0 / (4π) × Σ_j [q_j (r−r_j) / |r−r_j|³]`, where `q_j = ±(Br/μ0) (a/4)²`.

Analytic differentiation of this discretized expression provides `∂B_j/∂x_k`, used in the force calculation. The field matches the far-field dipole at 120 mm to within ≈0.05% in a tested set of directions; this does not establish near-field accuracy or measurement agreement. The only external field source in Step 4D is the rotating cube at `z = −distance`, with optional **static** horizontal displacement `magnet_x_mm`.

**Servo input assumption:** `φ(t) = φ0 + turn_deg × t / duration_s`. This represents a constant-speed motion. The INJORA continuous-rotation servo is speed-controlled, NOT an angular position actuator; without an encoder or camera-derived angle, this input is **not verified hardware motion**.

## Sheet state and mechanics

- 16 inextensible links of equal length `ds = L/16`, bending only in the x–z plane.
- Generalized state `q = [x_c/ds, z_c/ds, θ_1, …, θ_16]` and velocity `q̇`. Coordinates `x_c,z_c` are in meters in the physics, internally normalized by `ds` for conditioning.
- Link mass `m_i = ρ L w t / 16`; moment of inertia about segment center `I_i = m_i ds²/12`.
- Material-frame one-cycle magnetization **hypothesis** `β_i = 2π(i+0.5)/16 + phase`, with `m_i = M_s (w t ds) [cos(θ_i+β_i), sin(θ_i+β_i)]` in the x–z plane.
- Bending energy `U_b = (E w t³ / (24 ds)) Σ(θ_(i+1)−θ_i)²`; joint stiffness `k_b = E w t³ /(12 ds)`.
- Distributed force `F_i = (∇B_i)^T m_i`, and local torque about y `τ_i = m_ix B_iz − m_iz B_ix`. These contribute generalized forces through the link Jacobians.
- Gravity acts at each segment's center. Small assumed viscous translational/angular drags damp movement.
- Floor and obstacle apply approximate **unilateral penalty-normal contact forces** at the centerline nodes. A regularized Coulomb sliding-friction term uses `μ = 0.35` by default. There is no exact nonpenetration projection, full rigid-impact law, or self-contact.

The 16-link mass matrix is assembled from the positional Jacobians plus per-link rotational inertia. For each time step the numerical method solves a linearly implicit second-order update, including a centripetal velocity correction:

`[M(q) + Δt D + Δt² K] q̇_(k+1) = M(q) q̇_k + Δt [Q_mag + Q_g + Q_contact + Q_elastic − C(q,q̇)]`.

Then `q_(k+1) = q_k + Δt q̇_(k+1)`. Matrix `M(q)` is updated at each step; stiffness `K` is the local positive bending/contact approximation. **This is not nonlinear fully implicit FEM and it introduces numerical damping.**

A brief **numerical pre-load** at static angle 0° produces the starting curved shape; velocity is then reset to zero. This is an initialization convenience, not a measured initial pose.

## Nominal inputs — do not claim these were measured

| Input | Default | Basis |
|---|---:|---|
| Cube size | 19.05 mm | Project supplied N52 cube nominal size |
| Cube remanence | 1.43 T | Lower-end generic N52 published spec; actual cube not measured |
| Magnet center separation | 60 mm | User-selectable test setting, not measured apparatus distance |
| Cube turn | +360° in 8 s | Commanded constant-speed hypothesis; INJORA servo not characterized |
| Sheet length × width × thickness | 3.7 × 1.5 × 0.185 mm | **Published reference geometry**: Hu et al. (2018), Figure 1a; course sample unmeasured |
| Young's modulus | 100 kPa | Hypothesis; needs tensile/bending measurement |
| Sheet magnetization | 60 kA/m, one-cycle; model phase 0° | Assumed amplitude and implementation; Hu et al. Fig. 1a shows one-cycle profile and β_R = 45°. Do not equate phase conventions without Supplementary Information. |
| Sheet density | 1500 kg/m³ | Hypothesis |
| Obstacle | x=3.10 to 4.45 mm, h=10t=1.85 mm | Simulation-only assignment requirement |
| Contact stiffness / damping | 2 N/m / 0.00030 N·s/m per node | Numerical assumptions |
| Contact friction | 0.35 | Numerical assumption, not measured |
| Integration | 1 ms, output 101 frames | Numerical choice; not fully converged |

## Example result — conditional, not an experimental forecast

**Nominal N52, 60 mm center distance, 360° in 8 s, assumptions above:**

- A significant changing shape is computed, including an upright curled posture.
- Highest **tip/node** ≈ **3.39 mm** above the floor at some point. **This is not the height of the entire robot above the floor.**
- Max numerical whole-sheet clearance = **0 mm**, and **0 recorded airborne frames** under our chosen >0.05 mm whole-body-clearance criterion.
- **No complete obstacle traversal** is detected.
- Nominal center displacement at `Δt=1.0 ms`: **−2.69 mm**. When reducing to `Δt=0.5 ms`, it becomes approximately **−1.62 mm**. This is **not sufficiently converged for quantitative travel predictions**, so do not present the −2.69 mm as measured or reliable.
- Sampled penalty-contact penetration reaches ≈ **0.016 mm**. Contact overlap is not physically acceptable as strict nonpenetration; it is a numerical limitation.

**Interpretation:** A raised tip above the 1.85 mm step is **not** evidence of a jump or clearance. The hypothetical virtual-field Step 4C can clear the step but requires extra programmable fields beyond the given hardware. Step 4D should not be tuned to falsely manufacture a successful crossing.

## Numerical verification and remaining work

Automated tests cover: far-field cube/dipole comparison, analytic gradient vs finite differences, non-driven inertial translation, inextensible-link lengths, no magnetic forcing, weaker fields with distance, default vs finer-step sensitivity, step height, failure/airborne distinction, and regression of Step 2F/4B/4C. Test success establishes **internal consistency only**.

Before treating Step 4D as a hardware prediction:

1. Use Hu et al. (2018), Fig. 1a for the baseline sheet geometry (3.7 × 1.5 × 0.185 mm). Optionally measure the actual course sample to quantify fabrication differences; prioritize measuring observed shape/rolling response, and stiffness/magnetization calibration.
2. Measure the field using the shared Infineon magnetic sensor at several positions and orientations; fit magnet remanence and pole orientation.
3. Film the continuous servo (marked horn) to measure true angle vs time under load. The 360°/8s command is currently **assumed**, not demonstrated.
4. Measure flat-surface shapes and rolling displacement under fixed motor position, magnet distance, and frame-by-frame angles. Fit E/M/damping/contact to a subset; reserve the rest for validation.
5. Perform refinement in link count (8/16/24), time step, surface-charge grid, and contact stiffness; study loss of convergence and self-contact/curling.
6. Investigate friction, snap-through and true inertial launch only if the actual sheet and field measurements support them.
7. Separate **real-hardware feasibility** from the deliberately **virtual programmable-field obstacle study** in the report.

## References

- ME491/696 Fall 2026 Final Project Description, §4.1 (provided in the project).
- Wenqi Hu et al., *Small-scale soft-bodied robot with multimodal locomotion*, *Nature* 554, 81–85 (2018). DOI 10.1038/nature25443. Describes magnetoelastic locomotion; **not a validation of this code**.
- General N52 remanence specifications: published typical 1.43–1.48 T grade range (e.g. HYAB N52 product material spec, `https://hyab.com/uploads/pdfenfile/43-5643-10-en.pdf?id=6370`; not a measurement of supplied cube).
- Uniformly magnetized prism surface-charge formulation: classical exterior magnetostatic field representation; e.g. a 2026 literature discussion on rectangular-prism fields: `https://academic.oup.com/rasti/article/doi/10.1093/rasti/rzag015/8507240`.
