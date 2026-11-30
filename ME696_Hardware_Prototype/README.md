# ME 696 — Magnetic robot actuation hardware prototype

**An editable starting design, not a verified production assembly.** This package is intended to be copied into the existing `ME696-Magnetic-Soft-Robot` repository.

## Contents
- `hardware/cad/actuator_prototype.scad`: parametric OpenSCAD model of cube cup, bolted lid, rotor saddle, X-axis rail/slider and crank disk.
- `hardware/cad/stl/*.stl`: exported geometry prototypes for 3D-print fit checks. **They are not servo-model-specific.**
- `hardware/arduino/servo_bench_test.ino`: safe-range bench controller using Arduino `Servo.h`.
- `hardware/docs/BUILD_PLAN.md`: detailed assembly sequence, electrical wiring, safety requirements, limits.
- `hardware/docs/BOM.csv`: bill of materials and verification status.
- `hardware/docs/EXPERIMENT_LOG_TEMPLATE.csv`: field test recording template.
- `previews/actuator_layout.png`: OpenSCAD concept preview, **separated parts**, not a complete assembled machine.

## Open the CAD
Install OpenSCAD and open `hardware/cad/actuator_prototype.scad`. Change `part` to export any named part. Update dimensions after measuring your servos, servo horn holes, and magnet cavity fit. To regenerate:

```bash
openscad -o cube_cup.stl -D 'part="cube_cup"' hardware/cad/actuator_prototype.scad
```

## Milestone order
1. **Today:** photograph servo models; determine supply voltage and horn geometry; secure the magnet in a safe test fixture.
2. Test rotor *without magnet*, then inspect capsule fit with power disconnected.
3. Demonstrate controlled bending with the secured rotating magnet and stationary robot surface.
4. Prototype one motorized slider, test under no load, then add second positioning axis if time allows.
5. Record magnet placement and robot motion under repeatable commands.

## CAD readiness
The design is a parametrized **mechanism concept and fit-test STL package**, not a final ready-to-assemble X–Y stage. Before committing to printed final parts, add motor-specific horn attachments, guide retention, clearances, end stops, and rigid support for the heavy cube. Do not attach an N52 magnet to a continuous servo using a bare friction fit or only glue.

## Safety
The 19.05-mm N52 cube is a serious pinch/projectile hazard. Use an enclosed, positively bolted housing and secondary tether, keep hands/steel/phones away, and operate behind a transparent barrier. An Arduino serial STOP is not an emergency cutoff. Servo supply must match the specific servos; never connect the lab's 30V supply directly to them.
