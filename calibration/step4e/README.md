# ME 696 — Step 4E: Experimental calibration and validation kit

**Project:** Topic 1, millimeter-scale magnetic soft robot. **Status:** experimental data NOT YET collected.

## Files
- `docs/MEASUREMENT_PROTOCOL.md`: safe, reproducible first-day experimental checklist.
- `data/hardware_parameters.csv`: assumed simulator parameters versus actual hardware measurements (blank measured cells).
- `data/trial_log.csv`: trial-level experimental conditions; include at least three distinct controlled conditions.
- `data/frame_measurements.csv`: frame-based observed motion data; record `trial_id`, `time_s`, `x_mm`, `end_to_end_mm`, etc.
- `data/servo_angle_measurements.csv`: marked rotor angle/time; important because INJORA is speed-controlled.
- `data/field_measurements.csv`: optional Infineon sensor calibration measurements in mT.
- `data/step4d_reference_model_only.csv`: uncalibrated Step 4D simulation output for SOFTWARE CHECKS ONLY, NOT EXPERIMENTAL DATA.
- `scripts/compare_model_to_experiment.py`: CSV comparison, interpolation, MAE/RMSE, optional CSV of residuals. Requires only Python standard library.
- `tests/test_compare.py`: code verification using **synthetic** data (not measurements).

## First real experiment
1. With the motors unplugged, photograph the sheet beside a scale under good illumination. Measure its undeformed length, width and thickness (if possible with a microscope or calibrated measurement tool). Store dimensions in `hardware_parameters.csv`.
2. Mark the INJORA horn (not the magnet) for angle tracking. First characterize unloaded rotation at known commands on a correctly sized **regulated external** supply. The servo is speed controlled, not a precise angular-position servo. Do not use Arduino 5V for servo power.
3. Mount the N52 cube securely inside a tested mechanical enclosure **before** powered operation. No bare, unsupported spinning cube magnet. Ensure surrounding clearances/secondary retention.
4. In each trial record source video name, magnet center distance (not merely gap), actual magnet angle-versus-time, command, approximate camera scale, material/conditions, and x position and end-to-end distance of the sheet over time.
5. Reproduce matched conditions in Step 4D and export a CSV. Use this tool to calculate errors. Do **not** compare different conditions and label them a calibration fit.

## Compare measurements to model
At the repository root after extracting the add-on:

```sh
python3 -m unittest discover -s calibration/step4e/tests -v
python3 calibration/step4e/scripts/compare_model_to_experiment.py \
  --experiment calibration/step4e/data/frame_measurements.csv \
  --simulation calibration/step4e/data/step4d_reference_model_only.csv \
  --trial-id T01 \
  --out calibration/step4e/data/T01_residuals.csv
```

The comparison will *refuse* to invent results when the experiment table has no data. For a genuine comparison, the simulation CSV must correspond to that specific trial's actuation and geometry. Step 4D model output has columns `t_s`, `x_mm`, and `end_to_end_mm`; experimental data must include `time_s`, `x_mm`, and/or `end_to_end_mm`. The comparison removes the initial **x** offset (comparing motion from each run's starting position), but not end-to-end length.

## Critical qualifications
- The earlier Step 4D model assumes sheet dimensions **3.7 × 1.5 × 0.185 mm**; they are not verified sample measurements.
- Nominal cube edge **19.05 mm**; remanence, sheet modulus/magnetization/friction are assumed.
- The numerical default used constant-speed 360°/8 s; it does not describe a verified continuous-rotation servo motion.
- Model predicted travel was time-step sensitive. A low error on one trial would not itself establish numerical convergence or physical model correctness.
- The first required physical measurements are **flat-ground deformation and rolling**. The project obstacle experiment is **simulation-only**.
