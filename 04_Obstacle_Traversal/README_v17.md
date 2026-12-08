# ME 696 — v1.7 Full Magnetic Switch and Ground Impulse Diagnostics

This is a **diagnostic** of an assumed 12-link magnetoelastic strip. It **does not demonstrate physically credible jumping** or complete `h >= 10t` obstacle crossing.

## Main finding

For the paper-inspired `harmonic_minus90` magnetization pattern, a *hypothetical* 162° field rotation completed in 1 ms produces a **numerically repeatable** whole-strip ground-detachment interval beginning around 0.69 ms (under the 5 µm sample-gap and <1e-10 N total-force criteria). A no-switch control stays on the floor. Refining the timestep from 4 µs to 2 µs changes the reported start time from 0.692 to 0.690 ms and peak upward COM speed by roughly 0.013%.

**This is not a credible physical jump prediction:** the rapid-switch trajectory reaches approx. 66.7% estimated outer-fiber bending strain, and the finite-thickness centerline-clearance proxy becomes **negative** (approx. −0.185 mm). There are no self-contact reaction forces or validated large-strain constitutive model. The assumption of 1 ms 162° field rotation is not achievable using the measured servo speed: at 14.742 RPM, 162° takes approximately 1.83 seconds. Actual magnetic programming of the specimen remains unmeasured.

The `harmonic_45` no-switch candidate is unstable over 2 ms at these parameters and reaches around 0.0078 mm ground penetration (despite being static-equilibrated); **do not use it to claim a controlled takeoff**.

## Install & run on macOS

```bash
cd ~/Documents/ME696_Final_Project
unzip -o ~/Downloads/ME696_Full_Switch_Impact_v17.zip
python3 04_Obstacle_Traversal/model/test_segmented_impact_v17.py
python3 04_Obstacle_Traversal/model/segmented_impact_v17.py \
  --geometry 04_Obstacle_Traversal/results/v16_curled_takeoff/v16_equilibrium_nodes.csv \
  --out 04_Obstacle_Traversal/results/v17_full_switch \
  --figures 04_Obstacle_Traversal/figures/v17_full_switch
open 04_Obstacle_Traversal/figures/v17_full_switch/v17_impact_diagnostics.png
```

Default reproduces 2 ms `harmonic_minus90` control and hypothetical rapid-switch runs with `dt=4e-6` seconds; each run uses 25 ground-contact samples per instant (13 nodes + 12 centers). A separate `v17_convergence` result bundled here uses `dt=2e-6`. Running with `--dt 2e-6 --out .../v17_convergence --figures .../v17_convergence` repeats that verification.

**Note:** The script reuses model source files from v1.2 through v1.6, which you have installed. No previous model sources are overwritten. The installed v1.6 *equilibrium CSV* is used to reconstruct link angles without repeating expensive static optimization; it is a numerical snapshot, not experimental data. To freshly optimize, pass `--geometry ''`.

To run the slow servo comparison as a separate case, use `--cases no_switch rapid_switch servo_rate`. To run the problematic +45° case, use `--patterns harmonic_45`, with caution concerning stability and self-contact.

## Equations and diagnostics

- Per-contact penalty force: `N_i = max(0, k_n*depth_i - c_n*v_{n,i})` only for `depth_i>0`.
- Tangential force: `F_{t,i} = -mu*N_i*tanh(v_{t,i}/v_slip)`.
- Contact impulse: `J_n(t) = integral_0^t sum_i N_i dt` (left Riemann sum; approximate, not hard-impact impulse).
- Airborne condition: minimum node/center gap > 5 µm and summed normal force < 1e-10 N.
- Bending strain proxy: `radius * max(|theta[i+1]-theta[i]|) / link_length`.
- Finite-thickness self-contact is **audited only**; no reaction forces.

## Validity limits

Magnetization, stiffness, density, friction, damping, and external field are uncalibrated assumptions. Ground contact uses a penalty law and an approximate global horizontal stiction constraint. The 2 ms time window does not verify a completed landing cycle. The model contains **no obstacle**; no traversal pass is possible. The accumulated normal force integral is not a verified takeoff impulse under a contact-complementarity law.

## Artifact separation

- New script: `04_Obstacle_Traversal/model/segmented_impact_v17.py`
- New tests: `04_Obstacle_Traversal/model/test_segmented_impact_v17.py`
- Traces, sampled poses, and JSON: `04_Obstacle_Traversal/results/v17_full_switch/` and `.../v17_convergence/`
- Diagnostics figures: `04_Obstacle_Traversal/figures/v17_full_switch/`, `.../v17_convergence/`

Prior files remain unchanged.
