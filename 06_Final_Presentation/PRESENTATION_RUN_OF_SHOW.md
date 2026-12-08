# ME 696 Final Presentation — 12-minute rehearsal outline

| Slide | Target | Key message |
|---|---:|---|
| 1 — Title | 0:25 | Scope: actuation, modeling, experimental screening, contact study. Insert correct presenter name. |
| 2 — Research question | 0:50 | Why remote magnetic control; integrated workflow and evidence bounds. |
| 3 — Physical system | 1:00 | Stationary acrylic/sample; rotating cube translates in X/Y beneath it. |
| 4 — Fabrication | 0:45 | Show actual printed stage assembly and firmware commands. |
| 5 — Physical model | 1:05 | 12 rigid segments, bending and magnetic energies, dipole and quasi-static assumptions. |
| 6 — Numerical refinement | 0:55 | Free-translation vs fixed-x equilibrium; 0.319% energy change, **not** experimental accuracy improvement. |
| 7 — Baseline states | 0:55 | 428 predicted states, +4.172 mm candidate COM movement. No speed dependence. |
| 8 — Experiments | 1:00 | C01/C02/C03; RPM calibration; projected feature displacements not matched COM. |
| 9 — Validation | 0:50 | Show exactly what prevented a defensible prediction error. |
| 10 — Obstacle | 1:10 | Height h=10t=1.85 mm; 306 states; reaches wall, does not cross. |
| 11 — LIVE DEMO | 1:20 | Open public website if published, otherwise local website. Flat mode, Play, Pause, switch obstacle study, Reset. |
| 12 — Conclusions | 1:05 | Accomplishments and clear limitations. |
| 13 — Q&A | 0:20 | Invite questions. |

**Total target: ~11m 40s** plus transitions. Adjust based on instructor's actual time allocation.

## Presentation setup (Mac)

```bash
cd ~/Documents/ME696_Final_Project/05_Website/site
python3 -m http.server 8000
```

From a second terminal tab:

```bash
open http://localhost:8000
```

Check both modes, Play/Pause, Reset, and angle slider. Localhost is not a public submission URL. Download/keep the PDF in case PowerPoint loses formatting.

## Likely Q&A

**Did the model predict +4.172 mm in the physical experiment?** No. It is a conditional predicted COM displacement, not a validated measured rolling distance.

**Why not compute percent errors for the three conditions?** Video-based projected feature motions are not signed COM displacements at matched rotor phases. Camera movement and projection cause large systematic uncertainty.

**Why did the robot fail the 1.85 mm step?** The implemented prescribed-support quasi-static model reached obstacle contact but did not demonstrate physically consistent wall-to-top support transfer or forward crossing. The solver alone cannot establish real-world impossibility.

**Is the website a solver?** No. The current browser interface is an interactive replay of numerically computed states. The underlying model is solved in Python.

**What is the graduate refinement?** The fixed-position vs relaxed horizontal equilibrium study quantified an energy change (~0.319%). This is not the rubric's requested quantified improvement in *experimental* prediction accuracy.

**What is the main next experiment?** Fixed orthogonal camera, same-plane calibration fiducials, magnet pole/phase marker, multiple repeat trials, and matching centerlines or COM measurements.
