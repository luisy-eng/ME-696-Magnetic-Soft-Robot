# ME696 v1.6 — 12-link curled equilibrium and early-time takeoff diagnostics

This is a **screening stage**, not a physically certified jump or full obstacle traversal. It reuses v1.2–v1.5 source modules already installed in `04_Obstacle_Traversal/model/`.

## Reproduce from the project root

```bash
python3 04_Obstacle_Traversal/model/test_segmented_curled_v16.py
python3 04_Obstacle_Traversal/model/segmented_curled_takeoff_v16.py \
  --out 04_Obstacle_Traversal/results/v16_curled_takeoff \
  --figures 04_Obstacle_Traversal/figures/v16_curled_takeoff
open 04_Obstacle_Traversal/figures/v16_curled_takeoff/v16_initial_shapes.png
open 04_Obstacle_Traversal/figures/v16_curled_takeoff/v16_takeoff_diagnostics.png
```

## Default diagnostic

- Harmonic +45° and harmonic −90° material-frame magnetization designs.
- Ground equilibria from same horizontal seed, field at −90° initially.
- No-switch control, **hypothetical** 162° switch over 1 ms, and actual-speed **rate proxy** at max 14.742 RPM.
- Duration **0.4 ms** at 2 µs timestep, intentionally shorter than the hypothetical switch time; **this does not rule out a later jump**.
- Compute free-coordinate equilibrium residual, bending strain proxy, self-contact centerline and finite-thickness proximity, COM movement, penetration and flight windows.

## Initial results

| Pattern | Maximum hinge angle | Bending-strain proxy | Nonadjacent finite-thickness clearance proxy | Rapid-switch COM Δz in 0.4 ms | Flight? |
|---|---:|---:|---:|---:|---|
| harmonic +45° | 32.47° | 17.0% | −0.00494 mm (conservative proximity warning) | +0.002724 mm | No |
| harmonic −90° | 51.80° | 27.1% | +0.12333 mm | +0.001706 mm | No |

Both no-switch controls have negligible COM drift and both equilibria pass the v1.4 residual/friction-bound/penetration screen. The −90° material strain proxy is high and **not** proof of elastic viability. The +45° spacing warning is from a conservative capsule approximation; no physical inter-segment self-contact forces exist in the solver.

## Important limitations

1. Magnetization programming is **assumed**, not characterized on the user's physical strip; paper-inspired harmonic patterns are candidate designs.
2. Ground penalty contact is sampled at nodes and link centers; the model uses a global Coulomb-bound stiction idealization, not a local complementarity or impact law.
3. **Self-contact is audited after solving but not imposed** as a force or constraint. Negative finite-thickness clearance proxy should not be interpreted as collision-free.
4. 0.4 ms is shorter than the 1 ms field transition; **no flight in this test is not proof of physical impossibility**.
5. The model contains no step obstacle in the v1.6 run. The formal requirement `h >= 10 t = 1.85 mm` remains unsatisfied.
6. A further investigation should improve self-contact and constitutive large-strain physics before expanding field-switch duration and obstacle motion.

## Output files

- `results/v16_curled_takeoff/v16_summary.json`: detailed metrics and limitations
- `results/v16_curled_takeoff/v16_dynamic_trace.csv`: all actuation traces
- `results/v16_curled_takeoff/v16_equilibrium_nodes.csv`: equilibrium node coordinates
- `figures/v16_curled_takeoff/v16_initial_shapes.png`: computed shapes
- `figures/v16_curled_takeoff/v16_takeoff_diagnostics.png`: time histories
