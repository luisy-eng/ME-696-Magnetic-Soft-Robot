# ME 696 v0.16 — Node-0 release to node-12 support (exploratory)

## Purpose
This isolated trial follows the baseline v0.13 candidate branch to 326°, uses v0.15's prescribed negative-X sliding mode, detects a zero crossing of the **signed** node-0 normal reaction, and tests release of node 0 while holding node 12 at its existing world position.

**This is not a coupled Coulomb complementarity solver, dynamic locomotion simulation, or certified rolling distance.** Sliding direction is prescribed and the normal force is iterated. The new mode is a fixed-node-12 quasi-static equilibrium, with postprocessed force fits. A candidate satisfying these numerical screens is not necessarily dynamically reachable. The geometry is a 12-link centerline representation with limited collision checks. Density and mu are assumed, not calibrated. Results depend on mesh, step size, optimizer and model simplifications.

## Install
In `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v16_Node0_Release.zip
```

Extracts only `model/node0_release_v16.py` and `README_v16.md`; no existing model files are overwritten. Requires the existing **corrected** `contact_equilibrium_v08.py`, and scripts `sliding_trial_v15.py`, `multi_event_contact_v13.py`, `multicontact_friction_v11.py`, `contact_transfer_v09.py`, and supporting modules.

## Run

```bash
python3 model/node0_release_v16.py --end-deg 360 --step-deg 1 \
  | tee results/v16_terminal_log.txt
```

Saves `results/v16_release_trial.csv`. The replay of v0.13 is intercepted to avoid overwriting its CSVs, as in v0.15.

## Local reference result
With the currently bundled dependencies and reference parameters, the solver located a signed reaction event bracket [339.585938, 339.589844]°, candidate midpoint **339.587891°**. The node-0 sliding to node-12-supported trial passed the implemented checks with a **0.0380454 µm** re-equilibration displacement, a **2.106e-7** relative postprocessed force-fit residual, and positive fitted node-12 normal support. The candidate node-12 branch passed the same numerical screening through **360°**, where node 0 was **443.2109 µm** above the nominal floor and the fitted node-12 reaction was **10.015 µN**.

An earlier coarser 1° sliding continuation suggested a zero crossing around 339.63°. The difference highlights event-angle sensitivity to continuation procedure. **360° is not a complete revolution from the 90° starting state; that would reach 450°.** This benchmark does not validate motion between 360° and 450°.

## Next required checks
- Actual unilateral contact complementarity and tangential stick/slip consistency, solved simultaneously with geometry.
- Continuous finite-thickness self-contact/ground-contact and stability checks.
- Friction coefficient, material density, magnetic field and dimensional calibration.
- Experimental video comparison of centerline and actual displacement.

`candidate=True` in the CSV means only that the *implemented numerical screens* passed.
