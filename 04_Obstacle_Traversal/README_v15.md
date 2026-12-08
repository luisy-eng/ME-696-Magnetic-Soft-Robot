# ME 696 — v1.5 Magnetization Programming and Static Shape Study

## What this version addresses

v1.4 found a straight initial equilibrium for the assumed uniform tangent-aligned magnetization. v1.5 replaces that assumption with multiple *material-frame* candidate magnetization directions on the **existing 12 inextensible segments**. It uses the **same v1.4 grounded static equilibrium and v1.3 point-dipole field**; it does not alter those earlier scripts.

The source paper (Hu et al., Nature 2018, Supplementary Section S3, equation S3.1) specifies the profile

`m_material(s) = m [cos(2 pi s/L + beta_R), sin(2 pi s/L + beta_R)]`.

The model rotates this *material-frame* direction by each segment's current orientation. This is distinct from a uniform tangent-aligned magnetic moment. Paper examples use beta_R = +45 degrees and -90 degrees; the paper used programmed NdFeB elastomers with electromagnetic coils. We do not know whether the user's physical sample was magnetized using this technique.

## Reproduce on Mac

From `~/Documents/ME696_Final_Project`:

```bash
python3 04_Obstacle_Traversal/model/test_magnetization_patterns_v15.py
python3 04_Obstacle_Traversal/model/magnetization_patterns_v15.py \
  --out 04_Obstacle_Traversal/results/v15_patterns \
  --figures 04_Obstacle_Traversal/figures/v15_patterns
open 04_Obstacle_Traversal/figures/v15_patterns/v15_magnetization_patterns.png
```

Requirements: numpy, scipy, matplotlib. Existing versions v1.2, v1.3 and v1.4 must already be installed in `04_Obstacle_Traversal/model/`. This ZIP intentionally does not overwrite them.

## Verification and meaning

- The analytic distributed magnetic generalized force is checked against centered numerical derivatives of the patterned magnetic energy for all five patterns.
- Twenty independent seed-pattern solves (five patterns × four initial basins) were accepted by the static residual, global stiction-bound, and penalty penetration screens in the packaged default run. This is **not** a proof of globally stable equilibrium; these are stationary local equilibria only.
- Lowest-energy accepted poses among sampled seeds: uniform `0.0 deg` maximum hinge change, alternating `23.66 deg`, harmonic +45 `32.47 deg`, harmonic -90 `51.80 deg`, harmonic 0 `31.74 deg`.
- The max *outer-fiber strain proxy* for the harmonic -90 pose is **~27%**, invalidating an unqualified small-strain Euler–Bernoulli assumption. Material nonlinearities and self-contact are not certified.
- The current optimizer fixes node-0 X and checks the global stiction bound, not a full contact complementarity or stability calculation.
- All magnetic properties, mass density, Young's modulus, contact parameters, magnet position and magnetization programming remain model assumptions, not calibrated measurements of the sample.
- **No jump or obstacle traversal is demonstrated**. The next stage is to verify physical plausibility, characterize programming, and then compute force-driven impact transients from an admissible curled equilibrium.

## Files

- `model/magnetization_patterns_v15.py`: material-frame pattern definitions, energy-derived magnetic force, equilibrium screen, CSV and plot.
- `model/test_magnetization_patterns_v15.py`: patterned magnetic energy gradient checks.
- `results/v15_patterns/v15_pattern_equilibria.csv`: every seed result.
- `results/v15_patterns/v15_node_geometry.csv`: static node shapes.
- `results/v15_patterns/v15_summary.json`: selected results and limitations.
- `figures/v15_patterns/v15_magnetization_patterns.png`: overlaid shapes and segment angles.
