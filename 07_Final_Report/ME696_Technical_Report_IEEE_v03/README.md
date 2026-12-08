# ME696 Technical Report v3.0 — IEEE conference format

Individual author: Luis Hernandez. This is the updated course report, not a conference submission. The included PDF is seven pages in the official IEEEtran conference two-column format and uses the project’s verified numerical records, a reconstructed COM chart from logged values, and clearly labeled original educational schematics. The older technical report and IEEE/NeurIPS-style variants are not overwritten. Use this report instead of those older versions for the final submission.

## Links

- GitHub: https://github.com/luisy-eng/ME-696-Magnetic-Soft-Robot
- Website: https://me696-magnetic-soft-robot.onrender.com

Both are clickable in the title area and references. The original report recommended 8–10 pages; the two-column layout reduces pagination. No scientific sections were removed. This is a course report, not an IEEE submission.

## Optional (recommended): insert actual project evidence and rebuild

From the root of `~/Documents/ME696_Deploy`:

```sh
python3 07_Final_Report/ME696_Technical_Report_IEEE_v03/build_report.py
```

The script copies the actual complete-system photo, stage CAD image, and final v2.5 trajectory figure from the deployment repository or original workspace. It replaces the schematic in the hardware section with the actual photo/CAD pair, and adds the saved full-body traversal figure. The precompiled PDF remains unchanged if the script cannot find evidence or cannot compile. `pdflatex` is required to regenerate the PDF; if not installed, the evidence is copied first, and the source folder can be uploaded to Overleaf. Select `main.tex` as the main document. Compile twice. Verify final page count and layout after adding the actual images.

## Reproduction

From the repository root:

```sh
python3 -m pip install -r requirements.txt
python3 04_Obstacle_Traversal/model/test_hu_jump_energy_v23.py
python3 04_Obstacle_Traversal/model/test_hu_directional_jump_v24.py
python3 04_Obstacle_Traversal/model/test_hu_obstacle_jump_v25.py
python3 04_Obstacle_Traversal/model/hu_obstacle_jump_v25.py \
  --segments 12 --dt 4e-6 --duration 0.200 \
  --gap-mm 1.8 --height-mm 1.85 --width-mm 1.0 --field-off-ms 37 \
  --out 04_Obstacle_Traversal/results/v30_report_reproduction \
  --figures 04_Obstacle_Traversal/figures/v30_report_reproduction
ME696_ENABLE_LIVE=1 python3 -m web3d.server
```

The result paths avoid overwriting the saved reference case. The included graphs in `figures/` can be regenerated with `python3 make_figures.py` (Matplotlib/NumPy); their source values are the user's reported terminal results and repository calibration records. The actual physical hardware images and complete-body trajectory plot are added from the local project by `build_report.py`.

## Scientific qualifications

Successful sampled collision-free crossing is not a claim of physical jumping, complete numerical convergence, or calibrated experimental prediction accuracy. The C01 video-derived motion is especially unreliable; all three recorded feature displacements are not phase-matched COM measurements. The graduate requirement for quantified experimental accuracy improvement remains incomplete. The public server was configured for reference playback by default; live public solver access is not claimed.
