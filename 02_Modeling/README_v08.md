# ME 696 — v0.8 anchored-contact equilibrium benchmark

## Scope

**Not a rolling simulator.** This version provides a deliberately small, single-anchor contact benchmark using the existing dipole magnetic field and Euler–Bernoulli bending model.

- Gravity is included using an **assumed** density of 1800 kg/m³.
- A fixed material anchor is held at the ground; node clearances are constrained nonnegative.
- Shape and implied horizontal translation are evaluated together inside the energy minimization.
- A full-coordinate KKT force audit estimates the anchor tangential/normal reactions and secondary normal reactions.
- The script reports a *residual* identifying whether the candidate force set explains the equilibrium gradient.

## Install (from the 02_Modeling root)

Unzip this package into the **modeling root**, not into `model/`:

```bash
unzip -o ~/Downloads/ME696_v08_Contact_Equilibrium.zip
```

## Run

```bash
python3 model/contact_equilibrium_v08.py --angles 90 100 110 | tee results/v08_terminal_log.txt
```

Output: `results/v08_single_anchor_benchmark.csv` and `results/v08_LIMITATIONS.md`.

## Interpreting results

The solver may return `solved=True` while the KKT residual is high. This is an **unreliable force reconstruction**, not proof of rolling or even friction-feasible sticking. The current fit omits tangential forces at secondary contacts and does not optimize over contact states. The single-anchor kinematics also cannot pass contact-transfer events.

In a smoke test on a copy of the project modules, the 90°, 100°, 110° KKT residuals were approximately 6.3e-6, 0.776, 0.961, respectively. Those results are diagnostics, not validated physical forces. Implementing a mixed complementarity / contact-mode solver would be a separate project step.

## Provenance

The package contains only a new `model/contact_equilibrium_v08.py` script and this README. It does not overwrite earlier model versions or numerical results. Source modules from `model/` are required.
