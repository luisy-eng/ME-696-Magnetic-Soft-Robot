# ME696 v0.15 — conditional sliding-contact mode test

## Purpose
A narrow 326°–340° diagnostic of the existing magnetoelastic model. The previous v0.13 force-cone test stopped at 331°. This test asks whether a **prescribed contact mode** could admit a quasi-static equilibrium: endpoint node 12 stays fixed horizontally and vertically, endpoint node 0 remains on the floor but can move horizontally with a **prescribed slip direction**.

It does not determine that slipping begins at 327°, does not select a contact mode automatically, and cannot predict physical rolling distance.

## Install
From `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v15_Sliding_Mode_Trial.zip
python3 model/sliding_trial_v15.py --end-deg 340 --mu 0.35 | tee results/v15_terminal_log.txt
```

Requires corrected `contact_equilibrium_v08.py`, `multi_event_contact_v13.py`, and its existing dependencies. It adds only `model/sliding_trial_v15.py` and `README_v15.md`. It **does not overwrite the v0.13 CSVs** during the reference replay. It writes `results/v15_sliding_mode_trial.csv`.

## Equations and mode
For each trial direction \(s=\pm1\), the incremental local objective is
\[ U_\mathrm{elastic}+U_\mathrm{magnetic}+U_\mathrm{gravity}+\mu N_0^{(k)}s(x_0-x_0^\mathrm{prev}), \]
with iterative normal-force estimate \(N_0^{(k)}\). Endpoint 0 is at the floor and has a free horizontal coordinate; endpoint 12 is constrained to the floor and fixed at its previous world-space horizontal coordinate. All other node gaps are nonnegative. A signed, mode-restricted force fit checks \(T_0=-s\mu N_0\), \(N_0,N_{12}\ge 0\), and \(|T_{12}|\le\mu N_{12}\).

## Local benchmark findings
- Negative-X prescribed slip is **numerically admissible under these screens** for 327°–339°, including 331° where the stationary-anchor force-cone test stopped.
- At 331°, node 0 shifts roughly −16.55 µm relative to its previous 330° trial state, with relative mode-force-fit residual ~3.52e−4.
- At 340°, fitted \(N_0\) approaches zero; that state is **rejected** because it cannot sustain a sliding contact with positive load.
- Positive-X slip trial is rejected immediately at 327° (opposite displacement and force residual ~0.08).

These observations are **conditional on an imposed contact mode and friction coefficient**. They do not establish that the actual robot will slide, that node 12 will stick, or that a real, dynamically accessible path exists. The normal-force fixed-point iteration is exploratory, not a coupled complementarity solver; discretized centerline geometry and nonlocal finite-thickness self-contact remain incomplete. Sliding onset and endpoint behavior must be determined with a physically coupled scheme and experimental friction measurements. Test robustness to step size, mesh resolution, and optimization tolerances before quantitative claims.
