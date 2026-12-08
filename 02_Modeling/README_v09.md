# ME 696 v0.9 — Local contact-transfer candidate, 100–110°

This package contains `model/contact_transfer_v09.py`. It relies on your EXISTING **corrected** `model/contact_equilibrium_v08.py`, `magnetic_strip.py`, and `free_contact_strip.py`. It does not replace v0.8 or previous code.

## Installation

From `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v09_Contact_Transfer.zip
python3 model/contact_transfer_v09.py | tee results/v09_terminal_log.txt
```

## What this test does

1. Starts with the v0.8 node-8 fixed-anchor solution and continues across 90°, 100°, 101°.
2. At an **assumed** transfer angle of 101.8°, solves the old node-8 branch, records node 7's world-space horizontal coordinate, then prescribes node 7 as the new fixed anchor at that same world coordinate. The old node 8 x/z constraints are released.
3. Solves the newly anchored equilibrium through 110°, testing node floor gaps, positive normal fit, KKT reaction residual and an *illustrative* friction bound for the single anchor. All angles use gravity and the same magnetic/bending model as v0.8.
4. Writes `results/v09_transfer_trial.csv`. It halts instead of extrapolating when the numerical checks fail.

## Assumptions and limitations

- The transition angle and new node are **prescribed**, not predicted automatically.
- Quasi-static shape optimization; no dynamics, contact impacts, or sliding law.
- Finite-size strip thickness is approximated by a node-centerline floor gap; self-contact not enforced.
- Normal reactions and friction ratios are reconstructed after solving; they are **necessary diagnostics, not a coupled multi-contact friction solution**.
- If node 7 were not exactly on the floor at the switch, its vertical world position would jump. Inspect the printed `node7 gap before` to verify continuity; this run reports ~0 µm.
- Density (1800 kg/m³) and mu (0.35) are assumed, uncalibrated.
- Only a local contact-transfer *candidate* is demonstrated. Output horizontal reference positions are **not measured or validated rolling displacement**.
- The preexisting v0.8 uses a free-contact, gravity-free initial seed at 90°, followed by gravity-aware anchored equilibrium. It is not fully calibrated.

## Reference observations (12 segments; corrected v0.8)

- Around 101.8°: the signed node-8 reaction crosses zero in the old anchored model.
- At 101.8° node 7 is already at the floor, allowing the switch without a vertical anchor jump.
- After switching, node 8 lifts about 0.525 µm at 102° and about 23.275 µm at 110°.
- Force-fit residuals in this **trial** are around 10⁻⁶ or smaller across 101.8–110°. These are necessary checks only.

## Next research steps

Compute the pre/post node position difference at switching with a strict continuity tolerance; carry forward the full contact set and properly test tangential friction; then implement coupled mixed complementarity or dynamic contact mechanics. Compare with calibrated experimental measurements.
