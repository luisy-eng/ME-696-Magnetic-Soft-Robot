# ME 696 | Rotating Magnet Actuator v0.2 — print-first prototype

**Date:** 2026-11-30  
**Status:** Parametric CAD and mesh preflight complete; **NOT fit-tested, NOT safety-qualified**.

## What this is (and is not)

This is an **original adaptation** of the servo-driven permanent-magnet actuation principle demonstrated by Salehi et al. (2024), *Micromachines* 15(1), 112: <https://doi.org/10.3390/mi15010112>.

**The 2024 paper uses TWO N42 20 mm cube magnets rotated by TWO 180-degree MG996R servos, plus a Helmholtz coil system, at ~170 mm workspace offset, for a magnetic disk floating in water.** It does not disclose a tested STL assembly matching this project. These files are **not** downloaded/copyrighted original project geometry, and the proposed single-cube magnetic field **will not** reproduce that apparatus' field.

ME 696 Topic 1 instead supplies ONE ~19.05 mm N52 cube, ONE INJORA continuous-rotation winch servo, TWO DS3245SG positional servos, an Arduino Uno, and a preprogrammed soft sheet intended to roll on a flat surface. The prototype below prioritizes a safe mechanical fit of **one** rotary magnet module before X/Y positioning.

## Part files

- `stl/magnet_fit_coupon.stl` — print FIRST; checks the 20.15 mm cavity sizing (28 x 28 x 8 mm envelope).
- `stl/servo_window_coupon.stl` — print FIRST; confirms the INJORA passes through the window and whether its mounting ears align (84 x 40 x 4 mm).
- `stl/magnet_cup.stl` — 39 x 39 x 28.6 mm cup; 20.15 mm square cavity with an 8 mm bottom; 4 blind lid-screw pilot holes.
- `stl/magnet_lid.stl` — 39 x 39 x 3.6 mm top with shallow alignment lip (adds 0.55 mm). Print with broad flat face on bed and registration lip UP; invert for assembly.
- `stl/servo_stand.stl` — provisional 112 x 103 x 117 mm L stand with mounting slots and a 44.5 x 24 mm motor window.
- `cad/me696_rotating_magnet_v02.scad` — editable source; set `part` to select an object.
- `preview/actuator_exploded.png` — **concept preview**, includes nonprintable servo proxy. Position is illustrative, not a validated exploded assembly.

Five STL meshes passed automated checks for watertightness, consistent winding, and mm-scale bounds, **which does not establish printed fit or mechanical strength**.

## Your print order (November 30)

1. **Print coupons first** (can be fast): `magnet_fit_coupon.stl` and `servo_window_coupon.stl`. Check with magnet kept away from metallic calipers and electronics; do not force the magnet into a printed pocket.
2. If fit checks pass, print `magnet_cup.stl` + `magnet_lid.stl` in PETG, flat to the print bed. For test coupons and parts: **100% scale, mm units, ~0.2 mm layers, 4-5 walls, 35–50% infill, supports as indicated by slicer**. These are suggested starting settings, not structural proof.
3. Print `servo_stand.stl` only after measuring the servo-window coupon and confirming the mounting ear alignment; otherwise adjust the `.scad` parameters. Mount the stand to a **heavy, nonmagnetic base** or clamp it; the printed stand alone is NOT a safe magnet containment device.

## Assembly sequence (magnet stays OUT until final stage)

1. Power off and disconnect servo supply. Identify the actual north/south **faces** of the magnet. The N-S axis must be **perpendicular to the servo's rotation axis**, so rotating the magnet changes the external field direction.
2. Use a verified 25T original servo horn on INJORA. Attach horn to the servo spline with its correct original center screw. Do not 3D print splines.
3. With NO magnet in the cup, test the radial slots in the cup floor against the circle-horn screw holes. **Cup slots are designed to allow radii ~6.6–12.9 mm at 0/90/180/270 degrees. Actual horn pattern was not measured.** Use at least two diametrically opposed appropriately sized bolts/washers/locknuts or a purpose-made bracket; prove positive retention before driving. Ensure all bolt heads are below the cavity floor and clear of the robot magnet. Do not use glue alone.
4. Fit the INJORA in the servo stand window from behind the wall. Secure through the servo mounting ears using correct washers and bolts; do not rely solely on zip ties to retain a powered, rotating N52 magnet. Use backing washers for the open-ended INJORA ears. Mount base to a nonmagnetic bench.
5. Bench test **unloaded, without any magnet** using an external supply and Arduino, then stop and disconnect. Continuous-rotation servo PWM controls speed/direction, not absolute angle. A 360-degree magnet command cannot be inferred without a marker/encoder.
6. If all interfaces fit and retain securely, insert the N52 cube into the cup **with its pole faces on opposite sides, not pointing along the shaft**. Install a thin nonmagnetic liner/shim as needed. Attach the lid with four appropriate thread-forming fasteners into the blind pilots, or revise CAD for heat-set brass inserts. Inspect screw engagement, lid strength, and clearance. Do NOT substitute random screws that split the plastic.
7. Use a **rigid physical protective enclosure** around the rotating cup with adequate rotor clearance, and keep hands and electronics away. Do not spin the magnet if horn screws, lid screws, or stand are loose. Use a hardware power cutoff; serial `STOP` is not an emergency stop.
8. Place a separate transparent robot surface above and away from the magnet's full swept volume; start with generous clearance and step in only while observing field effects. Record center-to-robot spacing and actual orientation. The earlier manual tests showed mostly flipping; do not assume rolling will occur.

## Essential purchases / lab resources

- **Regulated 6 V servo supply**, current-rated for the load and short-circuit protected; use bench supply if available, verify actual servo current demand. Arduino USB power is NOT a servo supply. Arduino and servo supply grounds must be common.
- Correct horn bolts, backing washers, locknuts, M3-compatible lid fastening hardware, suitable nonmagnetic shim/liner, and rigid safety shield (polycarbonate or equivalent properly restrained barrier).
- Thin transparent robot surface, height-adjustable support (can be lab clamps), ruler/macro camera. Optional encoder or optical shaft marker to measure actual field angle.

## Design parameters that MUST be verified before spinning

- Actual N52 dimensions and lid internal fit: current assumed magnet 19.05 mm, 0.55 mm *per-side* cavity clearance.
- Actual circular horn bolt-circle radius and screw diameter. Cup screw slots are not a certified universal fit.
- INJORA ear-hole spacing and screws, motor-through-window fit, output shaft freedom, maximum magnet swept radius (~27.6 mm PLUS fastener heads).
- Correct insertion and pole orientation of magnet; verify the mounted cup does not crash into floor/stand/guard in a full rotation.
- No ferromagnetic loose items nearby. A 3/4-inch N52 magnet presents severe pinch, flying-object, and magnetic-device hazards.

## Software / validation bridge

Existing Python models use a dipole approximation and preliminary, uncalibrated deformation/contact parameters. For experimental comparison, record:
- magnet center-to-robot distance; orientation versus time (measured, not inferred from PWM);
- camera-calibrated sheet endpoints, shape, rolling/travel, three repeats;
- applied servo power settings, elapsed time, material/platform, trials that failed.

The paper's two-magnet + coils apparatus is not an experimentally validated parameter set for this single-cube adaptation.
