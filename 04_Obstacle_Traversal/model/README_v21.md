# v2.1: Gradient-assisted traversal

This is an alternative simulation-only strategy, not a prediction for the supplied harmonic strip/cube-servo hardware. It changes the magnetization to uniform tangent alignment and uses an ideal independently controlled bias field and linear gradient. The planar field B=[20 mT,0]+G(r-r_ref), G=[[a,b],[b,-a]], is curl-free and divergence-free; its gradient is selected by a saturated COM tracking controller using the instantaneous magnetic moments. Forces and torques follow from the field, not prescribed mechanical motion. The target COM follows a smooth lift/translate/lower reference; actual strip states are integrated with the existing v2.0 mass, bending and contact model. The controller is hypothetical feedback actuation, not a measured open-loop magnet sequence.

Obstacle: rectangular, 1.85 mm tall, 1 mm wide (chosen for this test), infinite out-of-plane extent. Contact uses a sampled capsule penalty and signed distance to the rectangle. Ground quadrature uses half weights at end nodes. The clearance audit evaluates 33 points per link and subtracts half the sample spacing, giving a conservative spatial clearance bound for each sampled state. Temporal clearance is not formally certified. Success also requires whole-strip crossing, low self-overlap, low floor penetration and settling. Material, magnetization and friction are uncalibrated; nonlinear hardening=1 is illustrative. No claim about supplied hardware feasibility or experimental validation. The browser viewer plays the calculated trajectory and does not recompute the dynamics.

Run from project root after installing v2.0:

    python3 04_Obstacle_Traversal/model/test_magnetic_traversal_v21.py
    python3 04_Obstacle_Traversal/model/magnetic_traversal_v21.py

Verification: repeat with --segments 24 --rtol 1e-5 --max-step 0.00025 and separate --out and --figures paths. Also repeat at --hardening 0 to check sensitivity. Compare summary clearance, final left edge, peak strain, field gradient and landing. Do not claim convergence from a single run.
