# ME 696 v0.10 — Automatic first contact-transfer event benchmark

This is a local **quasi-static candidate** contact-mode experiment. It does not establish physical rolling, calibrated friction, or dynamically achievable transfer.

## Install

Extract the ZIP into `~/Documents/ME696_Final_Project/02_Modeling/`. It adds `model/automatic_contact_transfer_v10.py` and this README only. The script imports your existing `contact_equilibrium_v08.py` (which must have the previous anchor-inequality fix) and `contact_transfer_v09.py`.

## Run

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
python3 model/automatic_contact_transfer_v10.py | tee results/v10_terminal_log.txt
```

Expected: detects a zero crossing of the *signed* reaction of the old anchor, brackets/bisects the crossing to 0.01 degrees, and attempts a world-space-continuous switch to candidate contact node 7. It then tries new-anchor configurations through 110 degrees. It writes `results/v10_auto_transfer.csv`.

In a local smoke test with 12 segments, assumed density 1800 kg/m³ and mu 0.35, event angle was approximately 101.808594 degrees, and candidate equilibria continued through 110 degrees. Exact numerical output depends on local dependencies and solver tolerances.

## Important limits

- The **event angle is detected**, not prescribed, but the **only transfer mode supported** is 8 to 7; this is *not* a generic active-set contact solver.
- The old-anchor signed normal and force-balance residuals are postprocessed. Sticking and friction are only screened after optimization; contact forces are not fully coupled into a complementarity solve.
- The tangent force applies only to the anchor; secondary tangential reactions are missing. No dynamics or contact impulses.
- The fixed world x of the new anchor is assumed (candidate sticking). Translations and reference coordinates are not physical rolling distances.
- Contact is node-wise and uses a tolerance; true finite thickness and self-contact not completely represented.
- If the necessary conditions fail, the script stops rather than extrapolating a physical trajectory.
