# ME696 v0.19 — automatic adjacent support-transfer screening

**Research candidate, not validated rolling.** All angles are magnet orientations; the target is 450° for a revolution from 90°.

This version **does not overwrite v0.18 or prior code**. It replays v0.18 through the 378.5°/379° bracket in memory, reconstructs signed reactions at nodes 10/9, tests a world-coordinate-preserving transfer at the zero crossing, then tests subsequent fixed-anchor equilibria. If a later anchor becomes inadmissible, it attempts to transfer to the adjacent lower-index node only if both nodes are contacting, the old signed normal crosses zero, the new signed normal is positive, and the numerical continuity/reaction/friction screens pass.

This is a **screening algorithm**, NOT a coupled complementarity contact solver; the model uses assumed coefficients and post-fit forces. A candidate event does not establish physical motion. For unexpected nonadjacent contacts, missing reaction support or solver failures, it stops.

## Installation

From your existing Mac modeling directory:

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
unzip -o ~/Downloads/ME696_v19_Auto_Adjacent_Transfers.zip
```

The ZIP only installs `model/auto_adjacent_transfer_v19.py` and this README. It requires the existing scripts `node11_to10_transfer_v18.py`, `node12_to11_transfer_v17.py`, `node0_release_v16.py`, `sliding_trial_v15.py`, and underlying v0.8–v0.13 source files.

## First benchmark

```bash
python3 model/auto_adjacent_transfer_v19.py --end-deg 382 --step-deg 0.5 | tee results/v19_382_log.txt
```

Then, **only after checking the first event and continuation**, optionally:

```bash
python3 model/auto_adjacent_transfer_v19.py --end-deg 400 --step-deg 1 | tee results/v19_400_log.txt
```

Output: `results/v19_auto_transfer_states.csv` and `results/v19_auto_transfer_events.csv` (the new v0.19 CSVs are overwritten on each v0.19 run). Existing v0.18 CSVs are not overwritten by reference replay. Archive v0.19 CSVs before running again if desired.

## Checks

- Event bracketing of the signed old-node normal reaction with a positive adjacent normal
- New node at the floor (within `--contact-tol-um`, default 0.25)
- World-coordinate reset and post-transfer jump (default ≤1 µm)
- Nonpenetration tolerance, optimizer success, constrained Coulomb-cone force-fit residual and new-node positive normal
- Stops when there is no screened adjacent transfer

## Verification status

The Python source was syntax-checked in the package-building environment. **The entire physics replay has not been locally verified** because of execution limits. Your Mac run is the decisive reproducibility check. Please share output, especially the first `EVENT 10->9` and subsequent states. Do not consider angles accepted by this script as proof of rolling or locomotion.
