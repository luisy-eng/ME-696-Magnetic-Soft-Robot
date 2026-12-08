# ME 696 — v0.4 obstacle support-mode continuation (experimental solver)

## Scope

This module adds **candidate floor, wall, and elevated-top supports** to the v0.3 obstacle-constrained quasi-static strip model. It uses the existing magnetoelastic energy from `02_Modeling/model/contact_equilibrium_v08.py`. It **does not** change the verified 02_Modeling baseline.

The step spans X=2.000–2.350 mm and has height 1.850 mm (10 × 185 µm nominal strip thickness). Segment nonpenetration is screened by sampled centerline points with circular t/2 offset. Actual finite-thickness self-contact, contact force complementarity, friction, and dynamics are not solved.

## Run

```bash
cd ~/Documents/ME696_Final_Project
python3 04_Obstacle_Traversal/model/obstacle_support_transition_v04.py \
 --baseline 02_Modeling/results/v21_full_cycle_geometry.csv \
 --model-dir 02_Modeling/model \
 --out 04_Obstacle_Traversal/results \
 --figures 04_Obstacle_Traversal/figures
```

Prerequisites: `numpy`, `scipy`, `matplotlib` and the 19 retained v0.24 modeling source files.

To investigate intermediate angles (can take longer):

```bash
python3 04_Obstacle_Traversal/model/obstacle_support_transition_v04.py \
 --baseline 02_Modeling/results/v21_full_cycle_geometry.csv \
 --model-dir 02_Modeling/model \
 --out 04_Obstacle_Traversal/results/refined \
 --figures 04_Obstacle_Traversal/figures \
 --angles 150 155 160 165 170 175 180 \
 --max-step-jump-mm 0.5
```

Do **not** loosen the jump threshold merely to present a continuous crossing: it is a screening rule, not a physics law.

## Trial result from packaged run

Using 150,160,170,180,190,200,220,260,296,320 degrees, 12 candidate support prescriptions per angle, and 0.5 mm maximum corresponding-node jump per angle sample:

- 150°, 160°, 170°: candidate local equilibria accepted and pose-to-pose gate passed (floor-supported node 6).
- 180°: local obstacle-feasible candidate found, but nearest attempted continuation displaced corresponding nodes about 0.515 mm, above the 0.5 mm gate. Stopped here. No later angles were processed in this run.
- **No obstacle-top transfer or complete traversal was established.** This does not prove traversal is physically impossible.

The choice and position of contact supports are explicitly prescribed candidates. Even a full sampled-angle sequence would need continuous collision checks, forces/friction, and confirmation that the entire strip crosses beyond the far obstacle edge. The image plots candidate poses, not a certified travel animation.

## Outputs

- `results/v04_support_path.csv`: retained poses and continuity verdict, including any diagnostic rejected final pose
- `results/v04_candidate_counts.csv`: accepted local equilibrium candidate counts at each processed angle
- `results/v04_summary.json`: explicit no-traversal result and model limitations
- `figures/v04_candidate_support_poses.png`: candidate equilibrium snapshots

## Next engineering improvement

Use angle continuation through 170–190° in 1°–2° increments, obtain genuine support force estimates, and implement a coupled floor/wall/top unilateral contact solver with a physically justified transfer/slip rule. Success must be established by the *whole strip* clearing the step without penetration, not just by any point reaching z=1.85 mm.
