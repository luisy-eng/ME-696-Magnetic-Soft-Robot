ME696 v0.6 — coupled single-node stick-anchor equilibrium diagnostic

Install from 02_Modeling/:
  unzip -o ~/Downloads/ME696_v06_Coupled_Contact.zip -d model/

Run:
  python3 model/rolling_contact_v06.py --segments 12 --steps 37 | tee results/v06_terminal_log.txt

Outputs:
  results/v06_contact_sweep.csv
  results/v06_contact_sweep.png
  results/v06_contact_shapes.png
  results/v06_LIMITATIONS.md

What is new:
  - In the minimization itself, horizontal offset is a function of link angles
    that holds the selected contact material node fixed in world coordinates.
  - A nonlinear constraint enforces node-wise floor nonpenetration.
  - Candidate new contacts and large jumps are diagnosed, and the model stops
    instead of inventing motion after an unresolved event.

What it does NOT do: automatically transfer the contact anchor; enforce Coulomb
friction/reaction forces; self-contact; dynamic rolling, slip, or measured travel.

This is a local constrained equilibrium diagnostic, not a validated rolling model.
Do not compare its final x with physical rolling distance.
