# Measurement protocol — Topic 1 (mm-scale robot)

## Equipment and readiness
- Arduino Uno + uploaded bench-test firmware (already communicating by serial)
- INJORA continuous rotation servo; two DSSERVO DS3245SG positioning servos
- 19.05 mm N52 cube, fully enclosed and mechanically retained in a tested printed assembly
- External **regulated 5–6 V** supply, sized for servo peak current; servo power path through properly rated wires/terminal connections, NOT ordinary breadboard power rails
- Common ground: Arduino GND connected to supply negative. Control only from Arduino D9 (X), D10 (Y), D11 (INJORA)
- Phone/camera on tripod, millimeter ruler or calibrated microscope scale in robot's movement plane, diffuse light, flat nonmagnetic surface
- Optional: lab Infineon magnetic sensor, digital caliper, slow-motion recording

## Before powering hardware
- Confirm actual servo voltage ratings and supply current capability, verify supply output with a meter, power off while wiring
- No permanent magnet mounted while first checking servo motion; test each servo independently without loads
- Confirm horn fasteners, cover fasteners, protective barrier, rotor clearance, and strain relief; keep fingers and metal objects clear during powered tests
- Read pin labels and cable colors on each *physical servo* rather than assume colors; INJORA often uses orange/yellow signal, red positive, brown ground but verify

## Scale and axes
- Establish robot plane x (forward) and z (height); photograph a known reference length at the *same distance from camera* as the sheet
- `mm_per_pixel = known_length_mm / measured_length_pixels`.
- Set t=0 at first magnet actuation, not at arbitrary video start.
- For `x_mm`, use the projected sheet center position (e.g., midpoint of the two ends if they're visible); use same definition across trials. Record positive x toward the intended travel direction.
- For `end_to_end_mm`, measure straight-line distance between the sheet tips, not the curved arclength.
- `body_angle_deg` optional; define it as angle from +x of the tip-to-tip vector (image +z upward). Be consistent.
- Record uncertainty when possible (e.g. pixel-scale and tracing uncertainty). The 0.185 mm assumed sheet thickness requires reliable measurement tools.

## Three conditions (minimum reporting plan)
- T01: fixed magnet height and a small unloaded rotation command; actual motor angle vs time measured
- T02: *different magnet center distance* with otherwise matching speed and filming conditions
- T03: reverse rotor direction or a different measured rotation rate; keep all other parameters controlled

These are proposed conditions, not completed trials. Choose distances inside the safe apparatus clearance and the current model's validated 60–130 mm domain. Record actual values instead of assigning arbitrary numbers.

## Field measurement (optional)
- With magnet mechanically fixed (servo OFF), measure Bx, By, Bz at several known sensor positions relative to cube center, e.g. 60/80/100 mm, only if sensor setup permits; keep sensor away from saturated near fields.
- Record sensor range, orientation, offsets and coordinate axes. Compare measured magnitude with computed field as sanity check, not a magnetization proof.

## Data collection per trial
1. Fixed camera + calibration ruler photo; note lighting, camera fps and scale.
2. Record empty-floor baseline. Note sheet rest shape.
3. Start video and log servo command, start timestamp and actual magnet angle (a marked horn is sufficient if resolvable).
4. Track center position, tip positions, end-to-end distance, pose angle at regular frames and export CSV rows.
5. Repeat at least three times per condition when feasible to estimate variation.
6. Make a matched Step 4D simulation with *actual measured inputs*, keeping model assumptions clearly identified.
7. Report MAE/RMSE for x displacement and end-to-end distance and compare baseline and refined model on **held-out** trials.

## Next-day lab priority
**First:** borrow a regulated high-current 5–6 V servo supply and inspect the 3D-printed fit parts. Without those, work on camera setup, measured geometry and videos only.
