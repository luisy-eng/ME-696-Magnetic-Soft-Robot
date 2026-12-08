# ME696 v0.13 — Multi-event contact-state screening

## Scope

A single stand-alone *driver* which imports the existing **corrected** v0.8 equilibrium model and the v0.9/v0.11 reaction fits. It automatically finds signed normal-force zero crossings and tries **adjacent**, currently touching successors. No event angle, successor material node, or number of transfer events is hard-coded. Existing model files are not modified.

**This is not a physically validated rolling model.** Each shape is minimized with one material anchor fixed in world coordinates, and normal/tangential forces are estimated after that solution. No simultaneous contact-mode motion law, slip displacement integration, full dynamics, calibrated coefficients, or verified self-contact for the finite-thickness strip. Discretization and density (1800 kg/m^3) are assumed. The accepted transfers are *candidate equilibria*, not proven physically realizable trajectories.

## Install

Unzip from the `02_Modeling/` directory. The ZIP contains only `model/multi_event_contact_v13.py` plus this README. It requires the already installed modules:
- `model/magnetic_strip.py`
- `model/free_contact_strip.py`
- `model/contact_equilibrium_v08.py` (the **corrected** version, without the redundant anchor inequality)
- `model/contact_transfer_v09.py`
- `model/multicontact_friction_v11.py`

## Run

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
python3 model/multi_event_contact_v13.py --end-deg 240 --step-deg 1 | tee results/v13_terminal_log.txt
```

For a longer **screening-only** run:

```bash
python3 model/multi_event_contact_v13.py --end-deg 450 --step-deg 1 | tee results/v13_extended_log.txt
```

Each run replaces only these v0.13 files:
- `results/v13_contact_states.csv`
- `results/v13_contact_events.csv`

Archive prior outputs before rerunning if desired.

## Checks and stop conditions

At each fixed-anchor configuration: SLSQP success and node-floor clearance; signed force-fit residual; nonnegative node-wise Coulomb-cone force-fit residual. When the current anchor's **signed** normal crosses zero, bisect angle, select adjacent near-floor node with largest **positive signed normal**, hold its current world x coordinate, re-equilibrate, and reject transfer if geometric reset/jump, residual, candidate force, or old-anchor release exceeds tolerance. No other contact switch is assumed.

The `signed_anchor_N_uN` can be artificially misleading when contact constraints are inaccurate or forces are nonunique. At most one successor is selected; branch jumps and multiple disconnected contacts are not rigorously resolved. A small force residual does **not** certify contact mechanics or frictional kinematic consistency.

## Local tests in reference environment

With the existing reference 12-link geometry and step 1°:

| Old→new | Candidate event angle |
|---|---:|
| 8→7 | 101.810547° |
| 7→6 | 145.904297° |
| 6→5 | 166.822266° |
| 5→4 | 180.587891° |
| 4→3 | 194.396484° |
| 3→2 | 215.759766° |
| 2→1 | 257.462891° |
| 1→0 | 292.388672° |

The 240° test accepted the first six events; an exploratory run to 450° stopped at **331°**, with a cone-fit residual 0.01120 exceeding the 0.01 threshold (last recorded 330°). Around 300°, nodes 0 and 12 were simultaneously near ground; this complex geometry needs scrutiny, including possible self-contact. Do **not** interpret continuation through 330° as validated rolling, nor infer displacement after stop.

## Recommended validation before accepting any physical prediction

Convergence tests in segments and angle step, finite-thickness collision/self-contact, distributed contact complementarity, frictional kinematic consistency and slip handling, physical parameter calibration, plus direct comparison to rolling video observations.
