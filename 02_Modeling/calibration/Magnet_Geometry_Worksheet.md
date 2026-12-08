# ME 696 — Magnetic actuator geometry calibration

**Purpose:** replace the example `magnet_z_m = -0.035` in the Python model with a measured magnet-center to specimen-center vertical separation. Do not modify the model until the reference points have been established.

## Coordinate conventions

- Acrylic/dish specimen **support surface** = `z = 0` (the strip rests on this surface).
- Positive `z` points upward.
- Magnet center is below the specimen at `z = -d_center`.
- Specimen **centerline** is approximately `t_strip/2` above its support surface when flat; for a model whose nodes represent centerline, use `d_center + t_strip/2` only if needed for the particular parameter definition. The current model places its grounded nodes at `t_strip/2` above `z=0`.

## Established and provisional measurements

| Symbol | Parameter | Value (mm) | Status |
|---|---|---:|---|
| `L` | Strip length | 3.700 | Hu et al. reference; not actual specimen measurement |
| `w` | Strip width | 1.500 | Hu et al. reference; not actual specimen measurement |
| `t_strip` | Strip thickness | 0.185 | Hu et al. reference; not actual specimen measurement |
| `a_cube` | N52 cube side | 19.050 | Nominal 3/4-inch cube; not caliper-confirmed |
| `H` | Existing caliper assembly span | 27.840 | Display photographed; endpoints not established |
| `t_dish_edge` | Dish edge/rim reading | 0.920 | NOT verified as dish floor thickness |
| `t_dish_floor` | Specimen dish support-floor thickness | — | Measure from an equivalent empty area or second dish without risk to strip |
| `t_acrylic` | Large upper acrylic plate thickness | — | Measure at accessible edge |
| `h_under_to_center` | Vertical drop from underside of main acrylic plate to magnet *center* | — | **Priority measurement**; choose cube center/axis marker, not holder outer edge |
| `d_center` | Magnet center to top of specimen-supporting dish floor | — | Calculate only when above dimensions and stacking order are verified |

## Preferred direct geometric calculation

**Only if** the dish sits on top of the large acrylic plate and the strip sits on the dish floor:

`d_center_mm = h_under_to_center_mm + t_acrylic_mm + t_dish_floor_mm`

This direct center measurement automatically includes offsets due to cup wall, magnet inset, and retaining lid, as long as the cube center is correctly located.

If instead measuring from the **upper face of the cube** with that face horizontal toward the strip:

`d_center_mm = h_under_to_cube_face_mm + a_cube_mm/2 + t_acrylic_mm + t_dish_floor_mm`

Do not confuse the edge/rim thickness with the floor thickness, and do not assume that the upper surface of the printed holder coincides with the actual cube face. For a cube that rotates about a horizontal axis, its *axis center* is often the more stable reference than its uppermost face.

## Measurement procedure — physical power disconnected

1. Disconnect servo motor supply; secure all magnetic parts. Keep hands and metal calipers clear of the moving mechanism.
2. Return X/Y to the approximate mechanical center before disconnecting power; do not command motion while the caliper is positioned near the magnet.
3. Photograph the **side view** showing the underside of the large acrylic plate and the center of the N52 cube or its rotation axis. Use a ruler at one side, not against the magnet. Identify both endpoints in the photograph.
4. Separately measure the acrylic plate at a free edge and the specimen dish's supporting floor (ideally on a spare dish).
5. Record which surfaces were actually touched or visually aligned. If the cube center/axis is hidden, write `not directly visible` and provide the side photo; we can derive an offset from the printed cup and lid *if* their installed orientation is confirmed.
6. Record at least two repeats and estimate uncertainty (e.g. +/-0.5 mm for a ruler), rather than assigning false micrometer precision.

## Model change after confirmation

In `02_Modeling/model/magnetic_strip.py`, update `Parameters.magnet_z_m` from illustrative `-0.035` m to `-d_center_mm / 1000`, where `d_center_mm` is measured relative to the model surface origin (subject to the centerline convention above). Also update the model parameter documentation with measurement photos and uncertainty. Do not substitute the existing `H=27.84 mm` without resolving its endpoints.

## Scientific caveat

Point-dipole field accuracy is poor if the observation distance is comparable to the cube size. Record `d_center_mm / a_cube_mm`; if this is near 1–2, a finite-cuboid field model or measured field calibration should be prioritized. Magnet grade and strip material remain assumed until independently sourced/calibrated.

## Specimen Dish Floor Thickness Assumption

The central floor thickness of the transparent specimen dish
is assumed equal to the measured rim thickness.

- Assumed dish floor thickness: 0.92 mm
- Measured acrylic platform thickness: 5.37 mm
- Combined thickness: 6.29 mm

This assumption has not been independently verified.
A sensitivity analysis should evaluate the effect of
uncertainty in the dish floor thickness.

## Nominal Magnet-Center-to-Strip Distance

Measured vertical distance from magnet center to acrylic underside:
34.73 mm

Measured acrylic thickness:
5.37 mm

Assumed dish floor thickness:
0.92 mm

Nominal center-to-strip separation:
34.73 + 5.37 + 0.92 = 41.02 mm

Model parameter:
magnet_z_m = -0.04102

Reference convention:
Dish upper surface z = 0.
Magnet center is below the dish at z = -0.04102 m.

Limitations:
- Dish floor thickness is assumed from rim measurement.
- No additional dish-to-acrylic air gap is assumed.
- The magnet-center reference is operator-identified.
- Measurement uncertainty is not yet quantified.
