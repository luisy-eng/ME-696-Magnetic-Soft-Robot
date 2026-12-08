# ME 696 — v0.8 full-step kinematic traversal benchmark

## Purpose

The course magnetic-topic rubric requires **complete simulated obstacle traversal with h >= 10 t**. For the project's t = 0.185 mm, the threshold is **h = 1.850 mm**.

Previous v0.7 contact-constrained equilibrium solves produced 306 configurations and **did not traverse the obstacle**. This **separate** v0.8 script demonstrates the existence of a *continuous, collision-screened, approximately inextensible, surface-following path* for a 3.7 mm strip over a rectangular step with h = 1.850 mm, width = 0.350 mm.

The trajectory is **prescribed kinematically**, not obtained by solving magnetic-actuation dynamics, equilibrium contact forces, or magnet motion. Therefore this does **not by itself establish full rubric compliance** or predict that the physical magnetically actuated strip can climb the step.

## Run

From `~/Documents/ME696_Final_Project`:

```bash
python3 04_Obstacle_Traversal/model/obstacle_traversal_kinematic_v08.py
open 04_Obstacle_Traversal/figures/v08_kinematic/v08_kinematic_traversal.gif
open 04_Obstacle_Traversal/figures/v08_kinematic/v08_traversal_poses.png
```

Requires NumPy, Matplotlib, and Pillow. For example, `python3 -m pip install numpy matplotlib pillow` in your intended environment.

## Output and physical cautions

- 101 uniformly sampled path-progress frames
- Collision-screened minimum obstacle clearance (using dense centerline and midpoint samples)
- Entire strip behind the step initially and entirely past the step finally
- Fixed material arc length 3.7 mm, with a smooth tangent-continuous route on both sides of the step
- Rounded-corner path radius R = 0.110 mm produces an estimated max outer fiber strain of **84.1%**, which may be beyond the strip's material capability; it is not a justified magnetoelastic equilibrium
- Magnet X/Y controls, rotor timing, magnetic forces, contact-normal forces, and Coulomb friction have **not** been solved
- A tube radius t/2 is used for thickness checking; this is not an exact rectangular cross-section contact model
- The path's geometrical progress is not an actuator command or a proof of physically feasible locomotion

### Recommended presentation wording

> "We constructed and screened a geometrically feasible continuous obstacle-crossing trajectory at the required 10t height. The trajectory demonstrates kinematic clearance only. The original force-based magnetic model stalled at the wall, and this geometric benchmark is not yet magnetically or materially certified."

## Suggested follow-up toward full credit

Implement an obstacle-aware free-translation magnetoelastic equilibrium solver and an actuation search with explicit contact-reaction, friction, bending strain, self-contact, and continuity constraints. Compare required torque and contact forces against the actual N52 field, magnet gap, and strip material measurements. Do not replace measured or force-based results with this geometric benchmark.
