# ME 696 Topic 1 — Actuation hardware, prototype design v0.1

**Scope:** Initial engineering design and test fixture, **not yet verified for your servo models**. Date: November 19, 2026.

## Goal from assignment
Build a motorized permanent-magnet setup able to control magnet position and rotation; record actuation conditions and robot deformation/steered rolling. Professor provides two 270° servos, one continuous-rotation servo, Arduino Uno, 3/4-inch N52 cube magnet, and pre-programmed magnetic sheet. An X–Y stage carrying a rotational magnet is an example, not an obligatory exact design.

## Proposed configuration

- Rigid nonmagnetic base, with one motorized X sliding module.
- A *second identical axis module rotated 90°* and stacked above the first with standoffs (Y stage). This is the final intent; **do not stack until the real servos' sizes and mechanical clearances are checked**.
- Rotating cube magnet held in a positively bolted clamshell on a continuous-rotation servo, using a stock servo horn adapter. Provide a secondary restraint and a nonmagnetic protective barrier. In this first CAD model the horn bolt pattern is only a pilot; measure the original horn and modify CAD before attaching the cube.
- A separate, stationary thin transparent sheet holder above/beside the magnetic rotor. Use an adjustable laboratory clamp stand to change orientation and separation during preliminary tests.
- Position servos move sliders via a Scotch-yoke mechanism: a crank pin mounted at radius r on the original horn moves in a transverse slot in the slider. The sliding rail must remain constrained so it cannot lift out. **Printed guide caps are not in v0.1; add after measuring print tolerance.**

### Why modular?
Two early videos mainly show flipping, so use a rotor-only manual fixture first to determine which orientation produces bending. Only build the two-axis stage once the robot's response to a horizontal-field rotation is confirmed.

## Measured vs assumed dimensions

| Property | Design reference | Verification before final printing |
|---|---|---|
| Cube magnet | 19.05 mm on each side | Verify actual magnet and pole direction |
| Magnet cavity | 20.35 mm square (0.65 mm per side clearance) | FDM test print + padding |
| Rotating magnet cartridge | 39 mm square, nominal 26.5 mm cup total height | Use rigid bolted cap, check actual horn and motor torque |
| Initial X rail | 160 x 90 mm | Check servo space and operating travel |
| Scotch-yoke crank radius | 10 mm | Check reach and horn geometry |
| Y-axis rail | same as X rotated by 90° | Check vertical spacing and assembly interference |
| Robot dimensions | Unknown physical sample | Don't assume Hu et al. reference dimensions equal this sheet |
| Position servo body/horn dimensions | **Unknown** | Measure with calipers or ask professor for model numbers |
| Continuous servo rated torque/voltage | **Unknown** | Check manufacturer datasheet before mounting magnet |

## Simple geometric estimate
For Scotch-yoke position with a crank radius r and a shaft angle theta measured from the center of motion:

    position(theta) ≈ r sin(theta)

Limiting to -60..+60 degrees yields ~17.3 mm total theoretical travel with r=10 mm. This is a *geometry estimate*, not a measured stage calibration. Reversing the stage orientation allows the same module to actuate X or Y.

## Print sequence / fastest path

1. Print `cube_cup.stl` and `cube_lid.stl` as **fit gauges only**; the lid must close without crushing the cube.
2. Verify magnetic axis, cube containment, servo horn coupling, and servo torque; **do not spin the magnet in an open test stand**.
3. Print `rotor_saddle.stl` and adjust its position/mount slots to the actual servo; make sure the rotor remains clear of glass and all wiring.
4. Print one `axis_rail.stl`, `axis_slider.stl`, `crank_disk.stl`. Check fit, travel, and stop positions with NO magnet installed.
5. Once the first axis works, print duplicate X/Y axis parts. Add appropriate vertical spacers, guide retention caps, and mounting fasteners after actual fit check.

### Parts to obtain in addition to supplied items
- Secure transparent **nonmagnetic** sample plate/stand and scale / camera support.
- External **regulated power supply** matched to actual servo rating (often 5–6V, **verify**). Choose current capacity based on **combined servo stall currents**; do NOT feed servos from Arduino's 5V pin or connect a 30V lab supply directly to servo power.
- A switch in servo-power line, fused distribution, common ground to Arduino, and suitable wiring.
- Nylon or brass fasteners near strong magnet when feasible, physical restraint / lanyard for magnet cartridge, safety glasses.
- Servo horns (typically supplied with servos), crank pins, washers, guide retention brackets/fasteners, and spacers.
- Optionally: angle/rotation reference mark and camera or encoder to estimate the actual continuous-servo shaft phase (speed command is **not** angle feedback).

## Wiring

    Arduino USB -> computer (control power)
    Arduino D9  ----------> X servo signal
    Arduino D10 ----------> Y servo signal
    Arduino D11 ----------> continuous servo signal
    External regulated servo V+ -> all three servo V+ leads
    External supply GND <------> all servo GND leads
    External supply GND <------> Arduino GND

Arduino GND must be common with the servo supply. Keep the external supply's positive motor voltage isolated from Arduino 5V/USB rail. Prefer a dedicated fused switch to shut off servo supply quickly.

## Microcontroller starter routine
1. Upload `servo_bench_test.ino` to Arduino Uno. Start **unloaded, without the cube magnet**.
2. Open Arduino Serial Monitor at 115200 baud, Newline setting.
3. Send `STATUS`; verify pulses are 1500us. If continuous servo creeps at 1500us, calibrate neutral constant unloaded.
4. Send `ARM` then `SPIN 1510` to check slow rotation. A 1.2-second watchdog returns speed to neutral; use `STOP` anytime. Reverse with `SPIN 1490`.
5. Send `X 1490` and `X 1510`, then `Y 1490`, `Y 1510`; check range/end-stops. The servo pulses are **not** X or Y millimetres. Recalibrate for each actual servo and stage.
6. Power off, verify rigid magnet capsule and rotor clearance with mechanical hand turn **before** powered magnet testing. Keep people and electronics clear.
7. For field measurements, log commanded pulse, *observed physical shaft rotation* (if measurable), magnet center position, magnet magnetic-axis direction, separation, video filename, and observed robot state.

## First experiment after mechanics
Test one axis at a time. Keep robot surface fixed. Mark magnet center-to-robot distance, then vary *field orientation* via the continuous servo under a carefully constrained speed command. Record whether the robot bends, flips, slides, or rolls. Compare with software only after dimensions and motion are measured.

## Known limitations / next CAD iteration
- No servo-specific bolt/spline holes: models differ. **Rotor cartridge cannot be attached to the horn safely without revising its pattern.**
- No final guide retention caps or integrated limit switches; current guide and Scotch-yoke are a geometry prototype only.
- The 270° servo range must be calibrated; `Servo.writeMicroseconds` does not by itself guarantee physical angular accuracy.
- A continuous servo controls **speed**, not precise angular position. For quantitative rolling experiments, add a position index/encoder or image-track the magnet's marker; or rotate at calibrated speed and log actual motion.
- Real mechanical loads may stall or overheat small servos; validate motor torque and supply current before loading.
- During near-field operation, the point-dipole software approximation may become inaccurate; log real magnet position and consider using a finite-cube field refinement.

## Documentation to gather now
Photos of all three servos including markings; body lengths/widths/heights; horn size and screw pattern; wiring colors; transparent sample support and approximate separation; N52 magnet pole direction. These details are enough to convert this concept to a final print-fit design.
