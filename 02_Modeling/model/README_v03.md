# ME696 v0.3 — Free horizontal translation (quasi-static)

This **extends the user's uploaded** `free_contact_strip.py` without changing its magnetic energy and grounded centerline geometry. It adds an optimization variable for global horizontal translation, **x in millimeters**.

## Installation

Copy `free_translation_strip.py` and `test_free_translation.py` to `02_Modeling/model/` **alongside** `free_contact_strip.py` and `magnetic_strip.py`.

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling/model
python3 test_free_translation.py
python3 free_translation_strip.py
```

Figure produced: `../results/v03_translation_comparison.png`.

## Equations and interpretation

Minimize over the link orientations `theta_i` and horizontal offset `x0`:

`E(theta, x0) = (EI/2ds) sum_i(theta[i+1]-theta[i])^2 - M*w*t*ds sum_i mhat(theta_i + beta_i) dot B(r_i(theta,x0))`.

Segment length `ds=L/N`; `beta_i = 2π s_i/L + beta0`. Positions are computed by integrating inextensible link directions, translating by `x0`, then shifting vertically until the lowest **node** is at `t/2`. The baseline uniform field is independent of horizontal position, so **cannot determine x0**. In dipole mode, horizontal field gradients create an energy preference within the specified numerical search window.

## Critical limitations

- **Not rolling physics:** no time, inertia, slip, dry friction, or contact forces; cannot predict speed, travel distance after 5 s, or reverse return.
- `x_min_mm`/`x_max_mm` are computational limits, not measured servo limits. If the result is on a boundary it does **not** establish a physical resting position.
- No free lift-off: at least one node is artificially kept in contact with the floor.
- Thin-link **node** clearance only, not full segment or thickness-exact contact for arbitrary rotations or intersections.
- Point-dipole field and strip stiffness/magnetization are **illustrative** and not yet experimentally calibrated.
- Local optimization with a few initial seeds cannot prove global equilibrium; multiple-start studies and full-shape mesh refinement remain needed.

## Next research steps

1. Calibrate magnet-center-to-strip distance, magnetic moment, material stiffness and strip magnetization.
2. Improve unilateral contact using actual segment-volume gap, gravity, friction and normal reactions.
3. Add a time-dependent contact dynamics model for rolling/obstacle traversal and compare with recorded trials.
