# Ground-contact strip prototype (v0.2)

This incremental prototype changes the original clamped-end formulation, but does **not** implement full free rigid-body/contact mechanics.

## Model variables and energies

One absolute tangent angle per rigid segment; elastic bending energy
`E_elastic = (EI / (2 ds)) sum((theta[i+1]-theta[i])^2)`;
magnetic energy `E_magnetic = - M A ds sum(mhat_i dot B(r_i))`.
The local magnetization direction is approximated by `theta_i + 2 pi s_i/L + beta0`.

## Surface constraint

A vertical translation of each candidate centerline places its lowest node at `z = thickness/2` above a rigid horizontal substrate. This guarantees *centerline* nonpenetration for the nodes, but DOES NOT enforce the full finite-thickness strip surface, contact complementarity, friction, lifting, rolling, or continuous-element self-contact. This deliberately restricts solutions to a persistent-contact regime.

No segment angle is clamped. The horizontal reference `x_offset_m` is prescribed, so horizontal body translation is NOT predicted. Without gravity/contact force balance, this is not yet a full free-body model. Use it for exploratory deformation patterns only.

## Numerical methods

SciPy L-BFGS-B minimizes a scaled energy using several starting angles. Because the projected floor position uses a nonsmooth `min` operation, the numerical derivative and optimizer success flag may be sensitive to contact switching. Zero-magnetization equilibrium is degenerate: the line search may return an ABNORMAL message even at exactly zero bending energy. A robust contact formulation with complementarity constraints or frictional dynamics is needed for high-confidence motion predictions.

## Run

```
python3 model/test_free_contact.py
python3 model/free_contact_strip.py
```

## Scientific limitations

- E and M are illustrative values pending calibration.
- Reference strip dimensions (Hu et al.) are **not** actual sample measurements.
- N52 cube is represented as a point dipole, inaccurate at near-field separations.
- The two field examples are **not** a controlled validation comparison.
- No output is a verified experimental prediction or a demonstration of rolling.
