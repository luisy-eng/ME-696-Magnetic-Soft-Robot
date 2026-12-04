# ME 696 — X–Y Lite v0.4 (reduced-print alternative)

**Prepared:** December 3, 2026. **Status:** Original editable CAD design, STL meshes checked; **not physically fit-tested or kinematically validated**. Units: millimeters (mm). This is a 3D-print prototype for bench testing, not a validated safety-rated magnetic actuator.

## Design intent and what changed

This option replaces the **21-piece v0.3 X–Y print set** with **5 required pieces** and an optional set of four printed feet. It retains two DS3245SG positional servos to position the existing INJORA stand in two perpendicular axes. The INJORA itself rotates the magnet. Neither the rotating magnet nor protective enclosure is part of this X–Y print package.

- The **guide tracks, side walls, and angled anti-lift lips are integrated** into `x_base.stl` and `x_carriage.stl`, replacing eight separately printed runners/rail caps.
- The **servo body apertures and adjustable ear-mount holes** are integrated into the base and X carriage, replacing two servo cassettes.
- The **stand mounting risers** are integrated into the Y carriage. They match the four slot centers in the original v0.2 INJORA stand: x = ±46 mm, y = −23 and +46 mm.
- Two printed **crank adapters** attach to the **original, metal- or factory-supplied servo horns**, not directly to the servo splines. Use two secure diametrically opposed bolts, never glue alone. Fit has not been verified on your particular horns.
- No separately printed rollers. A **properly secured M3 metal smooth-shank crank pin** engages each transverse yoke slot. Avoid threaded shafts rubbing on the plastic; a smooth pin/shoulder bolt and low-friction washer are preferable. Pin height needs physical adjustment.
- The raised base requires **four stable supports approximately 53 mm tall** to clear the under-mounted X servo. Print `foot.stl` four times **unless you have a rigid, firmly clamped, nonmagnetic elevated platform or appropriately rated stand-offs**. Bare loose long bolts do not automatically constitute a stable stand.

## Exact printing checklist

| File | Qty | Requirement | Geometry (approx.) |
| --- | ---: | --- | --- |
| `stl/x_base.stl` | 1 | Required | 220 × 198 × 30.3 mm |
| `stl/x_carriage.stl` | 1 | Required | 182 × 172 × 30.3 mm |
| `stl/y_carriage.stl` | 1 | Required | 138 × 146 × 14 mm |
| `stl/crank_adapter.stl` | 2 | Required unless stock horns can reliably mount pins directly | Ø36 × 5 mm |
| `stl/foot.stl` | 4 | Conditional; print for a freestanding raised stage | Ø27 × 53 mm |
| `stl/guide_fit_base.stl` | 1 | **Optional, recommended fit test** | 60 × 58 × 30.3 mm |
| `stl/guide_fit_slider.stl` | 1 | **Optional, recommended fit test** | 46 × 30 × 6 mm |
| `stl/motor_fit_coupon.stl` | 1 | **Optional, recommended servo fit test** | 85 × 46 × 6 mm |

**Five required parts without printed feet; nine with feet; up to twelve if you also print all three optional fit coupons.** The existing printed `servo_stand.stl`, `magnet_cup.stl`, and `magnet_lid.stl` are reused—not reprinted.

## Compared with v0.3

| Metric | v0.3 modular | v0.4 Lite | Notes |
| --- | ---: | ---: | --- |
| Required printed pieces, including feet | 21 | 9 | −57%; v0.4 can be just 5 with external rigid supports |
| Required pieces without feet | 17 | 5 | If both versions use equivalent external supports |
| Largest flat part | 240 × 226 | 220 × 198 mm | More usable space on X1 Carbon plate |
| Three structural plates (footprint) | 240×226, 190×198, 138×166 mm | 220×198, 182×172, 138×146 mm | Shorter print paths |
| CAD solid volume, with 4 feet | ≈1,092 cm³ | ≈921 cm³ | ~16% lower. **Not** slicer filament consumption |
| CAD solid volume, without feet | ≈1,005 cm³ | ≈834 cm³ | ~17% lower on like-for-like basis |
| Mechanical adjustability | Replaceable runner/cap elements | Integrated guides; harder to fix | Fit matters more on Lite |
| Servo mounting | Separate adjustable cassettes | Integrated servo slots | Compact, but poor fit might require reprinting a large plate |
| Rail retention | Screwed cap rails | Printed overhanging 45° lips | Verify layer strength, slide fit, and breakout resistance |

**No measured print-time estimate is provided:** real slicing time and filament consumption depend on filament type, layer height, walls, infill, brims, and supports. Reducing piece count by ~76% does **not** imply a 76% time saving. This design has a shorter total print path in its plates, but integrated rail geometry may be more sensitive to PETG warpage.

## Recommended Bambu X1 Carbon workflow

1. **Print the three small fit test coupons first**. `motor_fit_coupon` should accept the DS3245SG shell and match the original mounting ears; the two guide coupons should slide together by hand with slight free play but not excessive rattle. Print all at **100% / mm**. If either fails, adjust the editable `.scad` before committing to the three big plates.
2. Suggested PETG starting point: **0.20 mm layer height, 4–5 walls, 30–40% gyroid infill**, more solid walls around servo pin mounts and at thin guide lips. Check first-layer squish and filament dryness. Print with the broad flat bottom surface DOWN (models already exported with Z=0 on the build plate). Use an appropriate brim on large plates if needed.
3. **Plate A:** `x_base.stl` (220 × 198 mm). Check skirt/brim, exclusion zones, and travel path in Bambu Studio.
4. **Plate B:** `x_carriage.stl` and possibly the two small `crank_adapter.stl` prints if Bambu Studio safely arranges them.
5. **Plate C:** `y_carriage.stl`, plus four optional `foot.stl` if using printed feet. Arrange in slicer; verify all parts fit before slicing.
6. For the 45° guide lips, inspect layer-by-layer slicing; support may not be needed, but unsupported overhang quality is material/temperature dependent. Remove stringing and minor brim scars, then hand-fit without power. **Do not force a tight captured slide.**

## Mechanical assembly order — no electricity, magnet absent

1. With external motor power OFF, verify the two DS3245SGs individually, using the test coupons. If a servo does not sit within the hole opening and align with both original mounting ears, **stop and adjust the CAD**.
2. Securely support or clamp the `x_base` elevated at least ~53 mm over a rigid nonmagnetic bench; use four printed `foot.stl` if no equivalent stable supports exist. Install the X servo below the base at nominal shaft center (x = −65, y = −40). Its shell should enter the base's body opening; fasten through the servo's mounting ears into the direct plate mounting slots.
3. Slide `x_carriage` into the **open end** of the base's X rail pair. It rests on the two integrated runner tracks. Printed angled lips prevent easy vertical lift; do not lever, snap, or bend the lips to insert. Check easy translation with gentle hand force over a short stroke and no rail binding.
4. Mount the Y servo from below the X carriage at nominal center (x = 0, y = +40) relative to that carriage. Its shell passes through the **large clearance opening in the fixed X base** as X travels. Verify its body and wire have room over the intended X stroke.
5. Insert `y_carriage` through the **open end** of the upper Y rail pair. It rests on the X carriage's integral Y tracks. Check translation by hand. Do not attach the heavy INJORA stand until both axes move freely.
6. Bolt your **already-printed INJORA stand** to the four built-in 8 mm raised pads on `y_carriage`. The raised pads leave space below the stand for the Y yoke/drive pin. Verify stand bolt threads do not enter the servo path, and no pin head touches the stand base.
7. On EACH DS servo, attach its original supplied horn with its manufacturer center screw. If required, mechanically fasten a `crank_adapter` to that horn using at least two opposed bolts. Add a verified smooth M3 crank pin at **12 mm radius**, with positive retention. Work out Z engagement and fastener orientation to avoid protrusions. The crank pin must contact the **sides** of the 6.4 mm yoke slot and avoid the stand above it. **The actual servo shaft height and available pin height have not been measured**.
8. Verify manual, unpowered mechanism movement at small angles, **both directions**, with screws installed, checking clearance, friction, end stops, and rail lift. Since the axis positions are not calibrated in mm, stay within a *measured* safe stroke before doing any powered tests.
9. If the mechanism clears, test **one DS motor at a time** using the existing Arduino D9/D10 commands with very narrow incremental pulse changes. Do not assume `X 1400/1600` is a safe full-range command on the assembled mechanism. Its actual rotation-to-position relationship must be calibrated. All motor current must go directly to a suitably rated external 5–6 V supply with Arduino GND tied to COM. **The XP-580's 3 A fixed output is not enough assurance for two 45kg-class servos simultaneously**, even if it powered one unloaded servo.
10. The INJORA is still under diagnosis; do NOT attach the N52 magnet or spin it unless a positively retained magnet cup, lid, rigid guard, and emergency power-disconnect arrangement have been provided and validated separately.

## Why it might still need a revision

- Direct DS servo mounting **assumes approximate body 40 × 20 mm, mounting ear hole pattern ~49.5–55 mm, and shaft offset ~10 mm**; actual units and stock horns need physical verification. If fit differs, the integrated mount may be harder to correct than v0.3's separate cassette.
- The PETG slide **per-side fit gap is 0.9 mm**; the 45-degree anti-lift lip overlaps ~3.4 mm. Actual gaps depend on printer calibration. Part-to-part friction and load stability are unknown.
- **Two servo crank pins driving transverse slots** produce orthogonal motion in principle, but the pin diameter/height, rail lift, cross-axis interference, total safe travel, dynamic backlash, and overall stability have not been checked on real hardware.
- The two-axis stage is a **compact positioning prototype**, not a precision XY CNC. The upper stage may need tuning or a completely different actuation linkage if motor torque bends the plastic guides.
- No safety enclosure for a strong spinning N52 cube and no integrated sample stand; a separate appropriate rigid magnetic rotor guard and safe sample support are necessary before magnetic experiments.

## Package files

- `stl/` — eight unique mesh files: five part types including the optional foot + three optional fit gauges. The `STL` files are ready to import at **100% in mm**.
- `cad/me696_xy_lite_v04.scad` — editable OpenSCAD CAD; `part=` selects exports; `full_with_stand` previews the complete mechanical stack, including your earlier reference stand.
- `reference/servo_stand_v02_ALREADY_PRINTED.stl` — preview reference only. **DO NOT PRINT AGAIN**.
- `preview/xy_lite_with_existing_stand.png` — CAD assembly preview, motors and horn pin connections not included.
- `preview/xy_lite_exploded.png` — separated stage preview.
- `preview/v03_vs_v04_side_by_side.png` — comparison graphic.
- `PRINT_MANIFEST.csv`, `MESH_QA.json`, `COMPARISON.csv` — quantities, mechanical mesh preflight, comparison.
