# ME 696 v0.14 — Geometric screening audit

Copy `model/contact_geometry_audit_v14.py` into `02_Modeling/model/`.

Run from the Modeling root:

```bash
mkdir -p results/v13_verified_330
cp results/v13_contact_states.csv results/v13_contact_events.csv results/v13_verified_330/
python3 model/contact_geometry_audit_v14.py --end-deg 332 | tee results/v14_audit_log.txt
```

This **replays** v0.13, including its stopping test at 331°, and captures every evaluated state at and after 325° (including a rejected state at 331°). It regenerates v13 CSVs, so archive them first.

Measures the minimum centerline distance between segments separated by at least two other segments (index difference >= 3), line-segment intersections, strip thickness screening, endpoint separation, and contact reaction fit residuals. Pairs of almost-neighboring segments are excluded to avoid a geometrically trivial minimum distance equal to one link length.

Caveats: simplified 2D straight-link centerline and nominal thickness only; no continuous offset-curve collision, finite width deformation, friction dynamics, or experimental validation.
