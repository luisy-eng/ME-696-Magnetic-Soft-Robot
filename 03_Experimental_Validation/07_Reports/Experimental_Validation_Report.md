# ME 696 — Experimental Validation: Three Actuation Speeds

**Status:** Preliminary experimental screening, not a completed quantitative validation of predicted rolling displacement.  
**Date:** December 7, 2026  
**System:** Magnetically actuated soft strip, fixed robot-support plane, X/Y-translatable rotating magnet.

## Objective and model reference

Compare the existing quasi-static magnetoelastic candidate locomotion model with observations at three magnet rotation speeds. The baseline model reconstructs 428 states over a prescribed 90°–450° magnet-angle sweep and predicts **+4.172158692 mm signed center-of-mass X displacement** under its prescribed contact modes. The model has no rotor-speed dependence and does not independently predict the stick–slip history. Thus it supplies the same nominal angle-dependent reference for all three speed trials **only if** the same 360° interval, initial geometry, and field orientation are matched.

## Apparatus and setup

The INJORA INJS035-360 continuous-rotation servo was powered at a reported 5 V; the Arduino controller commands servo pulse widths rather than rotor angle. Two X/Y actuators position the magnet under the stationary, level robot support; magnet height is fixed. Strip-to-magnet lateral alignment was approximately center-to-center. The modeled magnet-center-to-robot-plane distance is **41.02 mm**, provisionally reconstructed from 34.73 mm (magnet center to acrylic underside) + 5.37 mm acrylic + 0.92 mm assumed dish floor. This is not an independent measured total. Caliper-measured dish outer diameter was **59.66 mm**.

Videos: Condition 01 `C01_SPIN1625_6RPM_Trial01.MOV` (14.064 s); Condition 02 `C02_SPIN1650_8p57RPM_Trial01.MOV` (18.082 s); Condition 03 `C03_SPIN1700_14p74RPM_Trial01.MOV` (20.650 s). Nominal frame rate about 119.95 fps. Recordings were made using a phone; camera framing differed, with pronounced camera motion for Condition 01.

## Servo speed calibration

Five observed revolutions were timed at each command, using $RPM=300/t_5$ and $T_{360}=t_5/5$. Only one timing measurement per command is documented, so repeatability bounds are unavailable.

| Command (µs) | 5 turns (s) | RPM | Seconds per revolution |
|---:|---:|---:|---:|
| 1625 | 50.00 | 6.000 | 10.00 |
| 1650 | 35.00 | 8.571 | 7.00 |
| 1675 | 25.50 | 11.765 | 5.10 |
| 1700 | 20.35 | 14.742 | 4.07 |

At 1500 and 1600 µs the rotor was observed not to move; it moved at 1625–1700 µs. Only 1625, 1650 and 1700 µs were chosen as validation conditions. The nominal 360° windows were 1.5–11.5 s, 1.0–8.0 s, and 1.0–5.07 s respectively. These intervals are based on average RPM **not measured rotor phase**; motor startup, drift, and speed fluctuations are not resolved.

## Image measurements and screening results

A human selected the visible dark strip feature at the beginning and end of each nominal one-revolution interval. Scale was estimated from the outside diameter of the dish. Condition 01 used the corrected ellipse **major-axis** calibration (1,418.58 px; 0.0420563 mm/px) at a different video time. Conditions 02 and 03 used manually selected rim endpoints (about 1,054.3 px and 932.8 px respectively). The last two are uncorrected projected feature distances, whereas the model output is a signed center-of-mass X coordinate; these are **not the same observable**.

| Condition | Command | Calibrated RPM | Nominal turn duration | Projected feature movement (mm) | Assessment |
|---|---:|---:|---:|---:|---|
| 01 / Slow | 1625 | 6.000 | 10.00 s | **20.818** | Particularly unreliable: major camera motion; no registration |
| 02 / Medium | 1650 | 8.571 | 7.00 s | **2.467** | Approximate feature displacement, not COM X |
| 03 / Fast | 1700 | 14.742 | 4.07 s | **5.354** | Approximate feature displacement, not COM X |

**Do not interpret these as physical per-turn center-of-mass displacement or calculate percentages against +4.172159 mm.** The results cannot establish whether the model agrees with observed translation. In particular, the Condition 01 estimate changed markedly across earlier image-analysis methods as camera motion was considered. Its 20.818 mm screening value must not be used as a locomotion claim.

### Quantitative screening comparisons (not model-validation errors)

The two more stable-screened measurements differ by **2.887 mm** (Condition 03 minus Condition 02); the ratio is **2.17**. Differences may originate from actuation rate, initial configuration, camera placement, point selection, or magnet phase. No measurement uncertainty or repeat trials are available to assign statistical significance. Condition 01 is excluded from any speed-effect inference owing to camera motion.

## Model comparison and discrepancy analysis

- **Different observables:** The model predicts signed COM X displacement while the videos use the magnitude of a manually selected dark feature's projected displacement. Direction alignment and COM estimation are absent.
- **Unverified phase:** Five-turn stopwatch calibrations estimate mean speed, not start/end pole orientation. A nominal-duration window is not guaranteed to contain exactly one revolution.
- **Perspective and parallax:** The circular dish appears elliptical; dish rim and strip lie at different heights. A single dish diameter cannot fully correct moving-camera perspective.
- **Camera motion:** Condition 01 moves appreciably. Attempts to register landmarks on the acrylic cover were unsuccessful (only 1/17 frames accepted), partly complicated by distinct reference planes; these attempts do not certify motion correction.
- **Physical-model simplifications:** The model is quasi-static; magnetic field uses a dipole approximation; friction coefficient μ=0.35 and material/magnetic properties are assumptions; the trajectory uses prescribed contact-mode switches and a sliding branch. The v0.24 force fits establish conditional numerical feasibility, not physical rolling or a coupled work/dissipation model.
- **Finite-thickness uncertainty:** The 12-segment geometry audit found a 183.374 µm minimum nonlocal centerline separation near 262° versus nominal thickness 185 µm; local mesh refinement changes this clearance. No full finite-thickness contact certification exists.

## Conclusion and rubric-aligned assessment

All three actuation conditions were performed, the motor speed calibration was quantified, and the videos were analyzed using a common screening workflow. **However, the requirement to compare model predictions with measurements using defensible quantitative displacement errors is not yet fully met.** The report supplies the results honestly and identifies specific discrepancies and reasons the comparison cannot be certified. Its strongest conclusions are: (i) the user observed the strip rolling under magnetic actuation, (ii) the rotation speeds differ as intended, and (iii) projected image-feature displacements are measurable but method-sensitive.

**Minimal optional improvement:** Without additional instruments, make one short tripod/fixed-phone recording with the dish and dark strip filling the frame, a mark at the strip plane, and the magnet pole phase visible or synchronized. Then measure signed motion along the same physical X direction for two frames exactly 360° apart; repeat for the three speeds if feasible. This would permit approximate percent errors with explicitly stated uncertainty.

## Data provenance and preservation

- Numerical baseline: `02_Modeling/results/v21_full_cycle_geometry.csv`, `v21_full_cycle_summary.csv`, v0.22/v0.24 audit outputs; these remain frozen.
- Raw Condition 01–03 videos: `03_Experimental_Validation/02_Experimental_Data/Condition_0X/`.
- Screening measurements: `03_Experimental_Validation/05_Quantitative_Comparison/three_condition_preliminary_results.csv` and v0.5–v0.7 selections.
- Original timing data: 5 turns in 50.0, 35.0, 25.5, 20.35 seconds for 1625, 1650, 1675, 1700 µs respectively at reported 5 V.

Before final submission, inspect `02_Modeling/results/` and verify the final simulation plots and tables.
