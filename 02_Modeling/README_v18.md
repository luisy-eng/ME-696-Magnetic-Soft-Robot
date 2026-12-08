# ME696 v0.18 — Node 11 → 10 Candidate Support Transfer

This is a standalone versioned addition to the existing ME696 Python modeling folder.

## Install

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
unzip -o ~/Downloads/ME696_v18_Node11_to10_Transfer.zip
```

## Run

```bash
python3 model/node11_to10_transfer_v18.py --end-deg 375 --step-deg 0.5 \
  | tee results/v18_terminal_log.txt
```

Output: `results/v18_node11_to10_trial.csv`.

## What it does

- Replays the v0.17 node-11 branch in memory through 368°; suppresses v0.17's output CSV write.
- Captures 367.5° and 368° configurations and brackets the signed node-11 normal reaction crossing zero, while verifying node 10 is contacting the floor and carries positive normal reaction.
- Re-anchors the strip at node 10 at its existing world X position, audits coordinate reset and max node displacement on re-equilibration.
- Continues a *prescribed sticking-node-10* quasi-static equilibrium branch, reporting old-node-11 clearance, force-fit normal, and Coulomb-cone residual.
- Writes a new v0.18 CSV only; leaves prior model scripts unchanged.

## Local benchmark (partial continuation)

```
EVENT bracket [367.609375, 367.613281] trial=367.611328°
  signedN11=-0.019228 uN, signedN10=+66.301645 uN
TRANSFER 11->10 reset=4.34e-13 um, jump=0.0183504 um,
  N10=+66.283 uN, cone=2.529e-06, candidate=True
368.0° node11 gap=+4.4471 um, candidate=True
368.5° node11 gap=+10.1143 um, candidate=True
369.0° node11 gap=+15.7327 um, candidate=True
```

The local longer run was interrupted after 369°, and **no outcome beyond 369° is asserted**. Event angle, friction coefficient, gravity density, 12-link discretization and dipole approximation are modeling assumptions or numerical choices; the resulting contact transfer is NOT physically certified rolling. A full continuum contact/friction treatment, dynamical slip and experimental verification remain outstanding.

## Requirements

Uses the existing `magnetic_strip.py`, corrected `contact_equilibrium_v08.py`, `contact_transfer_v09.py`, `multicontact_friction_v11.py`, `sliding_trial_v15.py`, `node0_release_v16.py`, and `node12_to11_transfer_v17.py` in the `model/` directory. Depends on numpy/scipy as those versions do.
