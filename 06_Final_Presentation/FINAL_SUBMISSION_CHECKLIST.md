# ME 696 — deadline-ready final submission audit

Working deadline: **December 8, 2026** (accelerated planning assumption). Rubric lists other formal dates; use your course announcement for the authoritative deadline.

## Project outcome (100 points)
- [ ] Check that assembled system is functional and agrees with as-built CAD and report. Make a short demo video if helpful.
- [x] Modeling files and baseline audits exist; ensure code and README are included.
- [ ] Three-condition validation lacks matched model–measurement error; **do not present preliminary projected distances as error**.
- [ ] Complete simulated 1.85 mm obstacle traversal has **not** been demonstrated. Include v0.7 contact study as limitation, not a passing attempt.
- [ ] Confirm five website sections, two animated replay modes, units, instructions, Reset, and experimental reference. Browser viewer is not a parameter-recalculating solver.

## Report package (100 points)
- [x] NeurIPS-style and IEEE-style report PDFs/LaTeX sources prepared.
- [ ] Verify actual author, affiliation, literature references, as-built parts and model values in report.
- [ ] Include Arduino *.ino source, the actual STL/CAD revisions, BOM/materials, assembly steps, all three original condition video files, model and obstacle CSV/results, and readme.
- [ ] Replace `[PUBLIC WEBSITE URL REQUIRED]` with real public site URL **only after confirming it loads outside your Mac**.
- [ ] Include an AI-use and verification statement (examples already in report). Explicitly label illustrative/AI-created visuals.
- [ ] Graduate rubric also requires justified refinement **and quantified effect on experimental prediction accuracy**; report marks latter as unfulfilled.

## Presentation (100 points)
- [x] 13-slide PPTX/PDF provided with presenter notes and demo run-of-show.
- [ ] Replace `[ADD NAME / TEAM]` and `[REPLACE WITH PUBLIC URL]` placeholders.
- [ ] Rehearse to allotted presentation time; make sure all members speak if group.
- [ ] Show website demo; keep a PDF backup and video recording if browser fails.

## Final numerical review — do not skip
- [ ] Revisit `02_Modeling/results/` and verify v21 full-cycle files; v0.22/v0.23/v0.24 audit outputs and figures.
- [ ] Check that 428-state flat-ground and 306-state obstacle replays use the appropriate data.
- [ ] Review `03_Experimental_Validation/05_Quantitative_Comparison/` for preliminary data labeling.
- [ ] Review `04_Obstacle_Traversal/results/v07_geometry/v07_motion_summary.json` for exact reported values.

## Suggested top-level deliverable directory (on your Mac)

```
08_Final_Submission/
├── 01_Reports/
├── 02_Presentation/
├── 03_Source_Code_And_Data/
├── 04_CAD_And_Firmware/
├── 05_Experimental_Evidence/
├── 06_Website_Source/
└── README_SUBMISSION.md
```

Do not copy the entire multi-gigabyte Project directory blindly. Select final source files, versioned numerical evidence, and required experiment videos. Keep backup copies of originals.
