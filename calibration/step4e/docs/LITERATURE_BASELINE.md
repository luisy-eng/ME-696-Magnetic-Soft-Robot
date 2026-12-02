# Step 4E — Literature-grounded baseline and measurement priorities

## What the uploaded sources actually establish

- **Project Description, §4.1, Topic 1** instructs students to use the initially programmed millimeter-scale magnetic sheet, with design parameters following Hu et al. (*Nature*, 2018), and consult the paper **and Supplementary Information** for model inputs. It requires **flat-surface deformation and rolling** data and numerical/experimental error comparisons. The ≥10t obstacle is a **simulation-only exploration**.
- **Hu et al., Fig. 1a, *Nature* 554, 81–85 (2018), DOI 10.1038/nature25443** explicitly labels **L = 3.7 mm, w = 1.5 mm, h = 185 μm = 0.185 mm**. The article describes Ecoflex 00-10 silicone with embedded hard NdFeB microparticles (average 5 μm diameter), with single-wavelength harmonic magnetization along the length. Fig. 1a depicts a **β_R = 45°** phase example.
- We **do not have the Supplementary Information** in the files used for this patch; detailed calibration constants, constitutive equations, and correspondence between its β_R and the software `phase_deg` need verification.

## Provenance rules used by the simulator

| Quantity | Software baseline | Source and interpretation |
|---|---:|---|
| Sheet length | 3.7 mm | Hu et al. Fig. 1a: published reference |
| Sheet width | 1.5 mm | Hu et al. Fig. 1a: published reference |
| Sheet thickness | 0.185 mm | Hu et al. Fig. 1a: published default, *slider remains adjustable* |
| One-wavelength magnetization | Assumed single cycle | General profile class in paper; precise implementation may differ |
| Magnetization phase | 0° model default | **Not** equated to the β_R = 45° example in Fig. 1a |
| Young's modulus | 100 kPa | Hypothesis until sourced/calibrated; **not claimed as published** |
| Magnetization amplitude | 60 kA/m | Hypothesis until sourced/calibrated; **not claimed as published** |
| Density | 1500 kg/m³ | Step 4D assumed value |
| Cube side | 19.05 mm | Course hardware nominal 3/4 in N52 cube |
| Cube remanence | 1.43 T | Representative grade value, *not measured cube field* |
| Servo 360°/8 s | Hypothetical linear rotation | The continuous servo controls speed, not absolute angle |
| Floor friction/contact/damping | Model assumptions | Not calibrated |

## Practical experiments we should prioritize

1. **Reference photo / geometry (quick)**: film or photograph supplied sample against a scale at the same plane. Exact thickness may be difficult to measure reliably: **do not delay the project to measure 185 µm** when a literature baseline is given.
2. **Flat-surface stationary field test**: record magnet distance, orientation, and a side-view photo of deformation; measure tip-to-tip distance and peak height/shape. Use enough clearance to prevent unwanted attraction/snapping, with stationary magnet when no secure motor rig is ready.
3. **Three controlled rolling trials**: use matched camera angle, known scale, magnet-to-sheet distance, and logged actual magnet angle/time; vary distance and rotation direction. Record displacement and tip-to-tip distance vs time. Repeat if feasible.
4. **Model comparison**: run Step 4D using real input trajectories where available, compare shapes and travel vs measurements; do not present assumed servo 8 s rotation as measured. Fit uncertain E/M/contact values using some trials and evaluate held-out trials.
5. **Simulation-only obstacle**: label virtual-coil field successes and hardware-constrained permanent-magnet failures as separate modeling scenarios; use actual h/t ratio and disclose contact assumptions.

## No physics re-tuning in this patch

This update **does not change the numeric defaults, magnetization phase, equations, or prior trajectories**. It updates source classification, UI explanations, documentation and structured API provenance so the research report can separate **published reference**, **hardware nominal**, **assumed**, and **measured** values. No new real experiment is claimed.
