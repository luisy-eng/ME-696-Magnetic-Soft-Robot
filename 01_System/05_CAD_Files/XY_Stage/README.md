# ME 696 — X/Y Stage CAD Inventory

## Main assembly (STL dimensions assumed millimeters)

| Model | Intended quantity | Mesh bounding dimensions (X × Y × Z) |
|---|---:|---|
| `x_base.stl` | 1 | 220 × 198 × 30.3 mm |
| `x_carriage.stl` | 1 | 182 × 172 × 30.3 mm |
| `y_carriage.stl` | 1 | 138 × 146 × 14 mm |
| `crank_adapter.stl` | 2 | 36 × 36 × 5 mm |
| `foot.stl` | 4 | 27 × 27 × 53 mm |

The four supplied `foot` and `foot copy` files are **byte-identical**; one `foot.stl` is retained and should be printed four times. The single `crank_adapter.stl` should be printed twice.

## Optional fit-check models

- `Fit_Test_Optional/guide_fit_base.stl`
- `Fit_Test_Optional/guide_fit_slider.stl`
- `Fit_Test_Optional/motor_fit_coupon.stl`

These are diagnostic/test pieces, not extra components required in the final assembly.

## Provenance and limitations

- Models in this package were copied from the supplied files with `(2)` in their filenames; content of each copied STL is unchanged.
- Meshes load as watertight triangles. Bounding boxes are geometry information, not verified measurements of printed parts.
- STL files do not contain authoritative unit metadata; millimeters is the working assumption matching the project design.
- Do not conflate nominal geometry with physical measured travel (approximately ±12.7 mm from user-reported center).
- INJORA stand, magnet cup/lid, testing platform, and assembly photographs are not included in these 11 uploads and should be collected separately.
