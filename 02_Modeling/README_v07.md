# ME696 v0.7 — Contact reaction consistency test

This is an exploratory diagnostic **not a rolling simulator**. It uses the active
`magnetic_strip.py`, `free_contact_strip.py`, and `rolling_contact_v06.py` in your
existing `model/` directory; it does not replace them.

## Installation

From `~/Documents/ME696_Final_Project/02_Modeling`:

```bash
unzip -o ~/Downloads/ME696_v07_Reaction_Diagnostic.zip -d .
python3 model/contact_reactions_v07.py --segments 12 --end-deg 230 --step-deg 10 --mu 0.35 \
  | tee results/v07_terminal_log.txt
```

## What it tests

For each fixed-anchor v0.6 equilibrium, the program independently computes
finite-difference derivatives of the ungrounded magnetic + elastic energy.
It fits nonnegative candidate vertical reactions at nodes within the 1 µm
contact threshold and one free horizontal anchor reaction. It reports the
relative stationarity residual. Because several physically necessary forces
and degrees of freedom are missing, a high residual is expected to reveal
inconsistency; it must not be interpreted as an accurate force prediction.

A small `apparent_t_over_n` is **not** evidence of feasible friction unless the
reaction fit is good, and even a good fit does not establish real sticking:
actual normal reactions are not uniquely identified, the model omits gravity,
other-node tangential forces, compliance, and dynamic contact transitions.
The script uses a conservative 5% normalized residual diagnostic flag; it is
an engineering screen, not a formal physical tolerance.

Outputs in `results/`: `v07_reaction_diagnostic.csv`, `v07_LIMITATIONS.md`.
The script may continue past the first two-region contact configuration only
to diagnose force residuals; this continuation is NOT a valid locomotion path.
