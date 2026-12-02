# ME 696 — Step 4B: Obstacle traversal under a virtual magnetic field gradient

**Purpose.** Add a *simulation-only* obstacle traversal study to the existing Step 4A web simulator. This is a reduced-order numerical exploration that supplements, **but does not replace**, the previously established Step 2F flat-surface deformation-and-rolling model. The default obstacle is **1.850 mm high** for an assumed robot thickness **t = 0.185 mm**, hence **h/t = 10**. The rectangle spans x = 3.10 to 4.45 mm.

## Important scientific distinction

The **actual supplied actuator** consists of an N52 neodymium cube magnet, two positioning servos, and one continuous-rotation servo. The **Step 4B virtual-gradient study** requires an **independently programmable magnetic field gradient in two directions**. Such a field cannot be commanded independently using the supplied single rotating cube and servos. This mode therefore **must not be called an experimentally feasible or calibrated motion sequence**. The simulation-only exploration is specifically permitted by the class project description; the design must explicitly state its feasibility limitations.

The field gradient numbers are **hypothetical** and not measured from hardware. The in-flight sheet curvature is frozen, and real microrobot contact is more complicated.

## Mathematical model (SI units)

1. The initial shape is a local equilibrium from the existing **16-link Step 2F energy-minimization** solver at the selected magnet distance. The segment angles θᵢ and programmed one-cycle magnetization directions define moments `m_i` (A·m²).
2. The effective magnetic moment is `m_eff = Σᵢ m_i`. The initial shape and material-frame magnetization remain **fixed** during Step 4B translation. **No dynamic shape changes or body rotation** are solved in this mode.
3. For each time step, a virtual, locally linear, curl-free and divergence-free 2D field is prescribed:

   `B_x(x,z,t) = a(t) x + b(t) z`

   `B_z(x,z,t) = b(t) x - a(t) z`

   Its gradient is the symmetric, trace-zero tensor `G = [[a,b],[b,-a]]`. This avoids an unphysical arbitrary `∂B_z/∂z` without a corresponding compensating component. The field has **not** been calculated for a real set of coils.
4. A hypothetical *feedback-aligned* gradient is selected so that `G m_eff = |m_eff| [g_x(t), g_z(t)]`. The two commanded gradients are in **T/m**. The resulting magnetic force is derived from `F_mag = ∇(m_eff·B) = Gᵀ m_eff` (N). This is **not a prescribed robot trajectory**.
5. The center-of-mass translation obeys

   `mass * d²r/dt² = F_mag − c * dr/dt − mass*g*z_hat + F_contact`.

   Here `mass = ρ L w t`, illustrative `ρ = 1500 kg/m³`, and `c = 1.3×10⁻³ N·s/m`. A Coulomb-like tangential contact threshold uses illustrative coefficient `μ = 0.5`. The velocity step uses implicit viscous damping to remain numerically stable at 1 ms integration steps.
6. Unilateral floor/obstacle contact is approximated by **thickness-radius beads** along each segment and swept-axis nonpenetration tests. Contact has **zero restitution**. The obstacle is a rectangular step with h ≥ 10t. Neither distributed beam contact nor self-contact is resolved exactly.
7. The commanded virtual lift pulse lasts **0.18 s**, and the horizontal-drive pulse lasts **0.85 s**, with short ramps. These times define the **field command**, not robot motion; position and crossing/failure emerge from integration.
8. **Traversal criterion:** the sampled sheet passes across the step above the obstacle top and later moves its leftmost point completely past the far face (`x_left > x1 + t/2`). The solver records contact counts, crossing time, height, and travel. This is a conditional numerical crossing, not real-world success.

## Default study and sensitivity

- Robot dimensions (assumed): 3.7 mm × 1.5 mm × 0.185 mm.
- Obstacle: x = 3.10–4.45 mm; h = 1.85 mm (= 10t).
- Virtual lift gradient 4.50 T/m for 0.18 s; horizontal gradient 1.40 T/m for 0.85 s.
- Default 2.0 s sequence; 161 recorded frames.
- With these **illustrative** assumptions, the numerical model clears the obstacle; with lift gradient set to **0 T/m**, the model blocks at the wall. Passing one numerical test is not validation.

## How to use the UI

1. Start the existing app with `python3 -m web3d.server` and refresh the browser (`Cmd + Shift + R`).
2. Open **Controls → Study → Obstacle traversal · Step 4B**. This switches to a **2-second** obstacle sequence; the sidebar shows virtual **Lift gradient** and **Travel gradient** sliders.
3. Click **Run simulation**. The result strip reports **Cleared the obstacle** or **Did not clear the obstacle**. Use **Play**, the timeline slider, 3D or 2D, and the plot beneath to inspect the entire path.
4. Change lift gradient to **0 T/m** and rerun. The model should fail because horizontal force alone does not get the sheet over the step.
5. Change the **Height ratio** from 10t to 20t or 30t and rerun to study limits.
6. Click **Export simulation CSV**. Results are tagged as *simulation-only*, with force, gradient, position, and contact per time step.
7. Switch back to **Flat-surface rolling · Step 2F** to recover the original unchanged solver and rolling plots.

## Checks and provenance

Run `python3 -m pytest -q tests/test_web3d.py tests/test_obstacle.py` from project root. Tests exercise Maxwell consistency (symmetric trace-zero gradient), both success and failure cases, 10t geometry, nonpenetration of sampled beam points at recorded frames, zero-magnetization behavior, valid input bounds, and regression of the original Step 2F mode. A timestep check compares Δt = 1.0 ms and 0.5 ms: default travel differs by approximately 0.0054 mm while both cross, which is a numerical sensitivity check, **not experimental validation**.

Sources: ME 696 Fall 2026 Final Project Description §4.1; existing project Step 2B / 2F Python code; Hu et al., *Nature* 554 (2018) for the broader magnetic soft robot system. Specific virtual gradient values, drag and friction are **assumed here**, not supplied by the paper.

### Limitations to include in the final presentation

- Virtual field gradients are **not achievable by directly commanding** the supplied hardware setup; a redesigned field source or separately controlled electromagnets would be necessary, and its feasibility has not been analyzed.
- The sheet is a **fixed-curvature rigid-envelope approximation** during its jump. Magnetic forces are computed from the *initial*, hypothesized magnetization profile, not a real measured one; this mode omits in-flight bending and reorientation.
- Discrete bead-envelope collision tests are not a high-fidelity contact mechanics or continuum solution. Reduced-order model predictions require mesh/time-step sensitivity tests and experimental calibration before quantitative use.
- The field is locally Maxwell-consistent but not designed for finite coil geometry, amplifier limits, or spatial field limits. The idealized gradient is independent of the physical N52 cube and servo kinematics.
- All results must be described as **conditional simulation-only exploration**, separate from flat-ground experimental model comparison.
