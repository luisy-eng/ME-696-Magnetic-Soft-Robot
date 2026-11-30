# ME 696 — Bambu Studio printing checklist

**Saved 2026-11-30 | Planned return: 2026-12-01**

These settings apply to **Actuator v0.2** `hardware/actuator_v02/stl/` and are initial process settings, not proof that a rotating magnet assembly is mechanically safe.

## Set before slicing

- Select the **actual Bambu printer, nozzle, build plate, and filament preset** in Bambu Studio.
- Material: **PETG preferred** for functional prototypes; PLA can be used for the **two fit coupons**.
- Nozzle: **0.4 mm** if that's what the installed machine has; select the actual nozzle.
- Layer height: **0.20 mm**.
- Wall loops: **4–5**.
- Sparse infill: **35–40%**, e.g. gyroid; tune if the lab recommends otherwise.
- Top/bottom solid shell layers: **5**.
- Units **millimeters**; object scale **100% (do not auto-resize)**.
- Use the correct printer/filament temperature profile, rather than copying arbitrary temperatures.
- Inspect **Slice Plate → Preview**, especially mounting slots, screw holes, magnet cavity, and support removal access.

## Orient and check five STLs

| STL file | Expected outer bounds, mm (approx.) | Orientation | Supports |
|---|---|---|---|
| `magnet_fit_coupon.stl` | 28 × 28 × 8 | Flat base down, opening up | Off |
| `servo_window_coupon.stl` | 84 × 40 × 4 | Large flat face down | Off |
| `magnet_cup.stl` | 39 × 39 × 28.6 | Solid base down, cavity up | Inspect; preferably off |
| `magnet_lid.stl` | 39 × 39 × 4.15 | Flat face down, alignment lip up | Off |
| `servo_stand.stl` | 112 × 103 × 117 | Broad base flat on bed, upright wall vertical | Inspect for overhangs |

- **Servo stand:** Print separately if practical. A brim may improve stability; verify clearance in Preview.
- **Coupon priority:** If printer time is limited, print the **magnet** and **servo** coupons first, check real fit, then print cup/lid and stand.
- Verify that no supports fill narrow holes or slots unless removal is feasible.
- Keep the N52 cube magnet away from the printer while operating.

## On collecting the prints

1. Test INJORA housing in the window coupon without forcing it.
2. Test N52 cube against the cavity coupon carefully; no powered spinning.
3. Verify magnet cup/lid fastener engagement, horn mounting hole alignment, and clearances before further assembly.
4. **Do not spin the printed magnet holder with an N52 cube** until enclosure fastening, horn retention, rotation clearance, protective shielding and external power are verified. Printed fit does not establish containment strength.

## Quick check before leaving lab

- [ ] Correct units and 100% scaling
- [ ] No unintentional model resizing
- [ ] Supports checked layer-by-layer
- [ ] Coupon fits checked if possible
- [ ] Photograph printed parts and note filament/printer used
