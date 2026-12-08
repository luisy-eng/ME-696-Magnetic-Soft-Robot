# ME 696 Final Project — Modeling

## Status and scope

**Baseline frozen:** v0.24 conditional quasi-static magnetoelastic/contact model. The computed 90°–450° magnet-orientation sweep represents **one prescribed 360° rotation**. The reconstructed, **model-predicted** horizontal center-of-mass (COM) change is **+4.172158692 mm**, with a vertical change of **+0.013021154 mm**. These are numerical predictions, **not experimentally measured locomotion or validated rolling**.

This directory is the archived and reproducible Modeling phase. Experimental Validation is a separate phase and should compare measurements against these predictions, not reinterpret them as observations.

## Folder layout

```text
02_Modeling/
├── model/                 # 19 retained Python source files and dependencies
├── results/               # Final geometry, figures, summaries and audit records
│   ├── modeling_baseline_v24/
│   ├── cleanup_verification/
│   ├── v23_local/
│   ├── v23_refined/
│   ├── v23_angular_05/
│   └── v24_friction/
├── validation/            # Existing evidence/data; preserve unchanged
├── _Archive/              # Reversible legacy code and intermediate results
└── README.md              # This file
```

Archives document the development history. Do **not** remove the archived scripts/results until the final submission and reproduction checks are secured. The `validation/` directory contains experiment-related data and is not cleaned by the modeling workflow.

## Model formulation (scope, not a complete derivation)

- Twelve inextensible centerline segments, nominal length **3.7 mm**, width **1.5 mm**, thickness **0.185 mm**. The centerline is represented by segment orientations.
- Quasi-static equilibrium uses the modeled elastic bending, magnetic, and gravitational potential energy, with nonpenetration constraints at material nodes.
- The applied field is represented by a rotating dipole approximation for an N52 magnetic cube. Baseline magnet center is **−0.04102 m** relative to the strip reference plane.
- Contact is represented by prescribed support/contact modes with reconstructed normal/tangential reactions and Coulomb-cone **post-fit** screening.
- The prescribed negative-X sliding interval and subsequent support transitions are **conditional modes**. The solver does not solve fully coupled Coulomb stick–slip complementarity, contact dynamics, or a complete work/dissipation balance.

For the governing implementation, inspect `model/magnetic_strip.py`, `model/contact_equilibrium_v08.py`, `model/multicontact_friction_v11.py`, and the continuation modules. Treat source implementation, rather than this overview, as authoritative for solver tolerances and discrete equations.

### Baseline parameters

| Parameter | Value | Qualification |
|---|---:|---|
| Young's modulus | 84,500 Pa | Baseline input; experimental confirmation required |
| Magnetization | 62,000 A/m | Baseline input; experimental confirmation required |
| Density | 1,800 kg/m³ | Assumed |
| Coulomb coefficient | 0.35 | Assumed; not calibrated |
| Strip length | 3.7 mm | Nominal geometry |
| Strip width | 1.5 mm | Nominal geometry |
| Strip thickness | 0.185 mm | Nominal geometry |
| Segment count | 12 | Baseline discretization |
| Magnet center z | −0.04102 m | Baseline geometry |

Additional magnet dimensions, remanence assumptions, and numerical scales are set in source and should be checked against the actual hardware before interpreting tests.

## Essential outputs (do not move without updating paths)

| File | Purpose |
|---|---|
| `results/v20_geometry_states.csv` | Reproduced final-angle tail, needed as input to v0.21 reconstruction |
| `results/v21_full_cycle_geometry.csv` | **Primary** accepted full-cycle state and node-geometry trajectory |
| `results/v21_full_cycle_summary.csv` | Baseline displacement summary |
| `results/v21_full_cycle_summary.png` | COM displacement visualization |
| `results/v21_early_events.csv` | Earlier transfer-event records |
| `results/v22_consistency_states.csv` | Per-state geometry and energy diagnostics |
| `results/v22_consistency_summary.csv` | Compact geometry/energy audit |
| `results/v22_consistency_overview.png` | Audit visualization |
| `results/v23_local/v23_local_resolves.csv` | Local 12/24-segment re-solves and parameter sensitivity |
| `results/v23_refined/v23_local_resolves.csv` | Local 12/24/36-segment re-solves |
| `results/v23_angular_05/v23_angular_summary.csv` | Early-phase half-degree step sensitivity |
| `results/v24_friction/v24_force_audit.csv` | Post-fit contact-force diagnostics |
| `results/v24_friction/v24_motion_intervals.csv` | Displacement interval classification |
| `results/v24_friction/v24_mu_refit.csv` | Post-fit friction coefficient sensitivity |
| `results/modeling_baseline_v24/` | Frozen key reference artifacts |
| `results/FINAL_REPRODUCIBILITY_LOG.txt` | Historical reproducibility evidence |

Other v0.19–v0.24 logs and plots may be useful and can remain in `results/` until the report is finalized.

## Reproduction — existing geometry and audit

Run from the root `02_Modeling/` folder using the Python environment containing NumPy, SciPy, and Matplotlib. The actual local environment should be documented before final submission (e.g. `python3 --version` and `python3 -m pip freeze`).

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
mkdir -p results/cleanup_verification

# Geometry/energy audit; writes to a separate verification directory
python3 model/physical_consistency_audit_v22.py \
  --input results/v21_full_cycle_geometry.csv \
  --output-dir results/cleanup_verification

# Friction and locomotion audit, also isolated
python3 model/friction_locomotion_audit_v24.py \
  --input results/v21_full_cycle_geometry.csv \
  --output-dir results/cleanup_verification

# Optional plots; use final geometry
python3 model/analyze_geometry_v20.py \
  --input results/v21_full_cycle_geometry.csv \
  --output results/v21_full_cycle_summary.png
```

**Expected checks on the baseline saved trajectory:** 428 accepted states, magnet orientation from 90° to 450°, COM X change +4.172158692 mm, 428/428 baseline post-fit Coulomb screens passing at assumed μ=0.35, and minimum screened nonlocal centerline clearance 183.374209 µm.

### Reconstructing the complete numerical history

The full-cycle output was produced from a series of inherited modules, not a single independent dynamic simulation. To repeat the conditional history (and regenerate the v0.21 geometry):

```bash
python3 model/full_cycle_reconstruction_v21.py \
  --tail-csv results/v20_geometry_states.csv \
  | tee results/v21_full_cycle_replay.log
```

The independent tail join was reported with **zero nodewise seam discrepancy** at 378.853516°. Replaying v0.21 can replace its CSV outputs, so make a separate backup of the baseline before executing this command. Earlier lower-level scripts may regenerate their own outputs; consult their source and README versions in the archive before rerunning them.

### Local refinement/sensitivity benchmark

```bash
python3 model/local_convergence_v23.py \
  --input results/v21_full_cycle_geometry.csv \
  --angles 260 262 264 \
  --meshes 12 24 36 \
  --output-dir results/v23_refined
```

At 262° the minimum **screened nonlocal centerline** separation was 183.374 µm (12 segments), 192.299 µm (24), and 200.242 µm (36). These are **local anchored re-solves**, not full-cycle mesh convergence. Material input variations of ±10% were also local equilibrium tests, **not** full-cycle output uncertainty intervals.

## Numerical results and interpretation

- Full prescribed rotation: **90°–450°**, 428 reconstructed accepted states, maximum sampled step 1°.
- COM displacement: **ΔX = +4.172158692 mm**, **ΔZ = +0.013021154 mm**.
- Interval-classified X displacement: fixed-anchor-equilibrium intervals +3.932687 mm; prescribed node-0 sliding intervals +0.165155 mm; support-transition intervals +0.074317 mm. This categorization is not a physical work or propulsion decomposition.
- Maximum nonlocal **centerline** penetration screen: min clearance **183.374209 µm** at 262°, compared with nominal thickness 185 µm; 12 sampled states flagged. No nonlocal centerline intersection was detected, but **finite-thickness collision freedom is not certified**.
- Modeled potential values: start −1091.61055 nJ, end −1083.49449 nJ. These are potentials at two externally actuated configurations, **not** a closed energy balance.
- Under a post-fit Coulomb refit of the same trajectory, 416/428 states pass at μ=0.25 and 428/428 at μ=0.35, 0.45, and 0.60. Changing μ in a force refit **does not** predict a new trajectory.
- Early-phase angular refinement from 1° to 0.5° yielded maximum COM-X difference about 0.00591 µm at comparable early states. The later history was reused: **full-cycle independent step convergence was not demonstrated**.

## Known limitations for the final report

1. Support changes and a negative-X sliding mode are prescribed and screened, rather than derived from a coupled friction/contact-motion model.
2. Quasi-static equilibrium does not model inertia, speed-dependent effects, dynamic impact, or unsupported phases.
3. The magnetic field is a dipole approximation; actual magnet and robot properties require calibration.
4. The friction coefficient and density are assumed and material parameter uncertainties are incompletely characterized.
5. The finite-thickness contact screen measures nonlocal centerline separation; it is **not** a 2D/3D finite-thickness collision solver.
6. Local 12/24/36-segment and early-phase angular checks do **not** demonstrate full-cycle mesh convergence.
7. No integrated actuator work, contact energy dissipation, or independently validated rolling gait has been established.
8. The modeled initial and final shapes are not exactly identical; periodic gait should not be assumed.

## Transition to Experimental Validation

Freeze this baseline before changing inputs. Plan a calibrated experiment under **at least three actuation conditions**, with controlled magnet orientation/height and documented sample geometry, recording deformation and COM displacement for each. Report predicted versus measured values and quantitative errors, with clear uncertainty and model limitations. Experimental discrepancies should be used to assess or revise the model rather than treated as proof that the conditional contact trajectory is dynamically accurate.

## Reversible cleanup

Unused source experiments and historical v0.3–v0.18 results are in `_Archive/`; restore manifests are stored with the archives. Never delete `_Archive/` or `validation/` as part of a generic cleanup without separately confirming a reproducible backup.
