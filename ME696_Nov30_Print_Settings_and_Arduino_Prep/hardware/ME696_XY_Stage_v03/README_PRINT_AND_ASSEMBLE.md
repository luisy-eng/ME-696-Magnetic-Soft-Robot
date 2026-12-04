# ME 696 | Two-servo X–Y positioning stage v0.3
**Date:** 2026-12-03 | **Status: printable CAD PROTOTYPE; mesh-checked, but NOT fit-tested or mechanically validated**

## What this kit adds to your existing print
These STL files provide the missing stacked X–Y positioning stage for **two DS3245SG 45KG positional servos**, and mount the **blue/white INJORA servo stand you already printed**. The existing stand and its magnet cup/lid are **NOT** to be reprinted. All dimensions are in **millimeters**. The design uses two orthogonal Scotch-yoke mechanisms (a pin on each servo horn drives a transverse slot in a carriage). The X servo is fixed under the base; the Y servo moves with the X carriage. The INJORA rotates the magnet separately. There are NO bearings/encoder, travel is limited and not calibrated.

**IMPORTANT:** The assembly drawing is a geometry concept: all three printed stage plates and stand are placed at the right *nominal* height, but the actual servo spline, horn, mounting ears, motor body, drive-pin elevation and hardware have NOT been tested. **No responsible design can promise no reprints without verifying these critical dimensions with your physical servos.** Avoid printing the three large plates until `servo_cassette.stl` fits a real DS3245SG and the intended crank/horn bolts can be secured.

## Print files / quantity
| File name | Quantity | External size (mm) | Use |
|---|---:|---|---|
| `servo_cassette.stl` | **2** | 104×62×6 | Adjustable motor-ear mount; **PRINT/FIT FIRST** |
| `crank_disk.stl` | **2** | Ø36×5 | Couples each stock horn to drive pin; **PRINT/FIT FIRST** |
| `pin_roller.stl` | **2** (print 2 spares if convenient) | Ø7×6 | M3 sleeve for yoke guide slot |
| `x_base.stl` | **1** | 240×226×26.6 | Lower fixed rail frame |
| `x_carriage.stl` | **1** | 190×198×26.6 | Lower X slider, upper Y guide walls |
| `y_carriage.stl` | **1** | 138×166×6 | Upper sliding deck; original INJORA stand bolts here |
| `x_runner.stl` | **2** | 170×9×14 | Supports X carriage from below |
| `y_runner.stl` | **2** | 9×146×14 | Supports Y carriage from below |
| `x_rail_cap.stl` | **2** | 226×17×4 | Prevents X carriage lifting away from rails |
| `y_rail_cap.stl` | **2** | 17×178×4 | Prevents Y carriage lifting away from rails |
| `foot.stl` | **4** | Ø27×53 | Clearance under base for vertical-motor bodies |
| `shim2.stl` | **2 optional** | Ø22×2 | Optional horn-height spacer; only if mechanically verified |
| `shim4.stl` | **2 optional** | Ø22×4 | Optional horn-height spacer; only if mechanically verified |

**21 required printed pieces total, plus up to four optional shims.** Print the *specified quantity* of each STL in Bambu Studio. The file itself contains ONE copy of that part.

### Existing v0.2 objects: DO NOT print again
- `servo_stand_v02_ALREADY_PRINTED.stl` in `reference/` is included **only so you can visualize the combined assembly**. It was copied from your November 30 print set.
- Existing `magnet_cup.stl`, `magnet_lid.stl`, the fit coupon and the window coupon are not part of the new X/Y stage.

## Before printing all: servo fit and drive check
Your earlier DS3245SG specifications (from photo-based research; **not verified with calipers**) were approximately **40.0×20.0×38.5 mm body**, overall ear span **54.5 mm**, **49.5 mm** along-ear mounting-hole separation, **10.0 mm** across-ear hole separation, with holes ≈**3.1 mm**. The cassette uses an **offset 45×25 mm** shell opening and elongated holes for mounting ears. It assumes the servo output shaft is roughly **10 mm offset from body center**; rotate the DS servo as needed so its shaft is closer to the cassette's `x=-12.5 mm` opening edge. **Only proceed with the whole set after confirming both mounts fit.**

The `crank_disk` has four radial M2.5-ish slots (nominal hole slots 3.0 mm wide at ≈6.5–12.5 mm radii); it requires the *actual 25T original horn*—never a printed spline. The pin hole is 12 mm from its center (M3 bolt through the disk with the `pin_roller` sleeve). You must verify **two diametrically opposed mechanical fasteners** between disk and horn, with enough material around all holes. If horn dimensions don't align, **modify the editable CAD before printing the large pieces**. The motor torque must not be transmitted through glue alone.

## Bambu X1 Carbon print settings
- Units **mm**, scale **100%**. PETG recommended; ASA only if you're already comfortable controlling warpage. **5 walls**, 0.20 mm layers, **30–40% gyroid infill** for plates; 50% or more for small horn-related components and loaded mounts. Print the horn-driven pieces with extra walls and inspect layer adhesion.
- All STL files are authored with a flat build face (Z=0). **Do not rotate the main assemblies onto their sides**. Use a **5 mm brim** on large plates, feet and thin runners if your slicer detects warpage risk.
- The biggest print, `x_base.stl`, is **240×226 mm**; Bambu X1C nominal usable platform is 256×256 mm but verify your build-plate exclusions and brim clearance in Bambu Studio. If excluded area is active, rotate/reposition or disable nonessential features appropriately; do not scale XY non-uniformly.
- No supports are intentionally required for the primary plates and rails. Small horizontal passages/bridges may require local review in slicer; check preview layer-by-layer.
- Print order: **both cassettes + crank disks first**, then the **three large plates** (one per build plate), then **runners, rail caps, feet, rollers and optional shims**. Keep filament dry.

## Hardware not 3D printed (essential)
- Two **working DS3245SG** servos with their **original matching servo horns and center screws**.
- The existing **INJORA continuous-rotation servo** and **existing blue/white printed stand** (diagnose this servo separately; it is not yet working reliably).
- Approximate fastener plan: **M3×10–14 screws** for sixteen rail-cap pilots (test print pilot hole before committing); **M3×22–25 + nuts / washers** for twelve carriage-to-runner connections; four M4 bolts/nuts for the INJORA stand; **eight M4 bolts/nuts** for the cassettes; **four long M4 bolts (~65 mm) + washers / nuts** to fasten the feet/base to a stable nonmagnetic bench; horn fasteners matched to your *actual* horns; two **M3 metal crank pins + small washers and locknuts** (pin elevation must be measured). **These counts are estimates; fit lengths and thread engagement to physical parts before powering**.
- Regulated appropriately current-rated **servo power supply**, external cutoff, insulated motor wiring, Arduino UNO (signal D9 X, D10 Y, D11 INJORA), all grounds tied to supply COM. The XP-580's fixed 5 V, 3 A output is **not adequate assurance of sufficient total starting/stall current for two high-torque servos at once**. Do NOT send motor current through a solderless breadboard.
- **Rigid nonmagnetic rotor guard** and rigid sample support (not included). A loose N52 cube is a severe hazard.

## Assembly sequence — unpowered, no magnet
1. **Fit-test servo cassettes** with one DS3245SG; check mounting ears + body + shaft orientation. Fit-test crank disks to actual supplied horns and select correct hardware. Check screw heads do not protrude into moving slots.
2. Attach **4 feet** under the lower `x_base`; bolt base securely to a heavy, stable nonmagnetic board. Verify a DS servo body has clearance below the base with its shaft upright. Cutouts are in the base for both servo bodies (the movable Y servo passes through the wide opening).
3. Attach the X DS servo using **one cassette underneath the X base**, motor-shaft reference point **(-65,-40) mm** relative to base center. The servo body passes through the shell opening. Mount the *original* servo horn and test disk but **do not add the drive pin until heights are verified**.
4. Bolt **two X runners** under `x_carriage` at y=±87 mm, with through-holes at x=-35/0/+35. Slide X carriage between the lower rails; verify it moves with low friction. Install the **two X rail caps** with their slight overhang; do not overtighten to bend walls. Keep the **lower X yoke slot** at x=-65,y=-40 over the stationary X motor horn.
5. Mount the second DS servo using the **second cassette underneath the X carriage**, shaft reference point **(0,+40) mm** relative to the *X carriage* center. Its motor shell must pass down through the wide clearance slot in the fixed base across the intended X travel. This connection must be established before closing the upper stage.
6. Bolt **two Y runners** under `y_carriage` at x=±60 mm, screws at y=-35/0/+35. Slide Y carriage between the guide walls on the X carriage, then secure the **two Y rail caps**. The Y yoke slot is at (0,+40), perpendicular to the X yoke. It must align with the moving Y servo horn.
7. Use four bolted holes at **(x=±46, y=-23 and +46 mm)** to secure your **existing INJORA stand** onto `y_carriage`. Confirm all moving parts clear the stand, motors, wiring and one another through the full intended motion.
8. Attach each stock servo horn with the correct original center screw. Fasten printed crank disk mechanically to the stock horn (if verified). Attach **M3 pin + printed sleeve** with a washer and locknut, check height and yoke slot clearances by HAND through limited servo travel. **Do not drive past end clearances**: the stage has no certified hard stops or calibrated travel.
9. Only after a successful **unloaded mechanical fit**, test ONE DS servo at a time on D9 / D10 using narrow safe position commands and measured current. There is **NO automatic guarantee** that 1400–1600 µs gives any chosen number of mm; you must calibrate stage displacement vs PWM.
10. Return to the INJORA servo only once its intermittent/uncontrolled behavior is resolved; then install a positively contained N52 magnet and a real protective barrier. **NEVER spin an uncontained magnet.**

## Key dimensions / compatibility notes
- Existing INJORA printed stand: STL X width 112 mm, Y depth 103 mm; four base mounting slots at x=±46 mm, y=-23/+46 mm; Y carriage slots are paired to these actual v0.2 coordinates.
- Stage fixed base: 240×226 mm; X carriage 190×198 mm; Y carriage 138×166 mm. Sliding wall-clearance target ≈0.65 mm **per side**. Lower runner height 14 mm; stacked slot clearance ~14 mm. PETG contraction, bed compensation, and actual screw protrusion can change real clearance.
- Two motor reference shaft centers: X (-65,-40) fixed base; Y (0,+40) moving with X stage. **Serious risk** if a motor's actual servo shaft is offset differently from cassette assumptions.
- Circular servo motion transmitted through Scotch yoke is nonlinear; mounting at the wrong phase can jam. Start near servo mid-travel and manually establish a safe ± small angle range, with software limits below actual hard-contact locations. Both axes are for *small positioning moves*, not precision CNC.

## Validation status / honest limitations
**Checked automatically**: exported mesh topology (watertight, one connected solid per STL), bounding boxes, OpenSCAD render, X1 Carbon nominal bed size, and top-stand bolt pattern copied directly from original CAD.
**NOT verified**: DS3245SG mounting ear holes on actual samples, shaft-to-bracket offset, horn bolt-circle, pin stand-off Z heights, slide friction, structural sag, clash at maximum stroke, power/current under combined load, exact 3D print contraction, any load with magnet. Consequently the package is a **complete first-print X–Y prototype set**, not a guarantee that no print revisions will ever be needed.

## Files
- `stl/` — the thirteen unique STL files; print indicated quantities.
- `cad/me696_xy_scotch_yoke_v03.scad` — parametric/editable OpenSCAD source; change `part=` or `openscad -D` to reexport.
- `preview/xy_stage_with_existing_INJORA_stand.png` — actual CAD assembly preview with the previously printed stand.
- `reference/servo_stand_v02_ALREADY_PRINTED.stl` — assembly reference, **do not print again**.
- `PRINT_MANIFEST.csv` — part quantities for planning.
