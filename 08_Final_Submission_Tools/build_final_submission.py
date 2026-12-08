#!/usr/bin/env python3
"""ME696 non-destructive final submission bundler (Python standard library only)."""
from __future__ import annotations
import argparse, csv, hashlib, json, os, shutil, sys, time, zipfile
from datetime import datetime
from pathlib import Path

EXCLUDE_DIRS = {'.git', '__pycache__', '.venv', 'venv', 'node_modules', '_Archive', '.DS_Store', 'cascade-backups', '08_Final_Submission'}
EXCLUDE_EXT = {'.pyc', '.pyo', '.tmp', '.log', '.bak', '.lock'}
VIDEO_EXT = {'.mov', '.mp4', '.m4v', '.avi'}
CAD_EXT = {'.stl', '.step', '.stp', '.3mf', '.f3d', '.f3z', '.scad', '.dxf', '.obj', '.iges', '.igs', '.gcode'}
MAX_SINGLE_FILE = 1_000_000_000


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def walk_files(base):
    if not base.is_dir():
        return
    for root, dirs, files in os.walk(base):
        dirs[:] = sorted(d for d in dirs if d not in EXCLUDE_DIRS and not d.startswith('.'))
        for filename in sorted(files):
            p = Path(root) / filename
            if p.is_file() and not p.is_symlink() and p.suffix.lower() not in EXCLUDE_EXT and not filename.startswith('._') and filename != '.DS_Store':
                yield p


def select_files(root, kind, with_videos):
    """Return (source_path, canonical_relpath) for selected deliverables."""
    collections = [
        ('07_Final_Report', '01_Reports'),
        ('06_Final_Presentation', '02_Presentation'),
        ('02_Modeling/model', '03_Source_Code_And_Data/02_Modeling/model'),
        ('02_Modeling/results', '03_Source_Code_And_Data/02_Modeling/results'),
        ('02_Modeling/README.md', '03_Source_Code_And_Data/02_Modeling/README.md'),
        ('02_Modeling/Parameters.md', '03_Source_Code_And_Data/02_Modeling/Parameters.md'),
        ('04_Obstacle_Traversal/model', '03_Source_Code_And_Data/04_Obstacle_Traversal/model'),
        ('04_Obstacle_Traversal/results', '03_Source_Code_And_Data/04_Obstacle_Traversal/results'),
        ('04_Obstacle_Traversal/figures', '03_Source_Code_And_Data/04_Obstacle_Traversal/figures'),
        ('03_Experimental_Validation/00_Protocol', '05_Experimental_Evidence/00_Protocol'),
        ('03_Experimental_Validation/01_Equipment_and_Calibration', '05_Experimental_Evidence/01_Equipment_and_Calibration'),
        ('03_Experimental_Validation/03_Model_Predictions', '05_Experimental_Evidence/03_Model_Predictions'),
        ('03_Experimental_Validation/04_Data_Processing', '05_Experimental_Evidence/04_Data_Processing'),
        ('03_Experimental_Validation/05_Quantitative_Comparison', '05_Experimental_Evidence/05_Quantitative_Comparison'),
        ('03_Experimental_Validation/06_Figures_and_Plots', '05_Experimental_Evidence/06_Figures_and_Plots'),
        ('03_Experimental_Validation/07_Reports', '05_Experimental_Evidence/07_Reports'),
        ('05_Website/site', '06_Website_Source/site'),
    ]
    if with_videos:
        collections.append(('03_Experimental_Validation/02_Experimental_Data', '05_Experimental_Evidence/02_Experimental_Data'))
    else:
        # Lightweight non-video sources from experimental data are useful in both packages
        collections.append(('03_Experimental_Validation/02_Experimental_Data', '05_Experimental_Evidence/02_Experimental_Data'))
    yield_seen = set()
    for src_rel, dst_rel in collections:
        src = root / src_rel
        entries = [src] if src.is_file() else walk_files(src)
        for p in entries:
            if p.suffix.lower() in VIDEO_EXT and not with_videos: continue
            if p.stat().st_size > MAX_SINGLE_FILE and not with_videos: continue
            rel = Path(dst_rel) / (p.relative_to(src) if src.is_dir() else Path())
            if str(rel) not in yield_seen:
                yield_seen.add(str(rel)); yield p, rel

    # Search for CAD, firmware and assembly instructions anywhere in project, excluding generated output.
    for p in walk_files(root):
        rel = p.relative_to(root)
        if p.suffix.lower() in CAD_EXT or p.suffix.lower() == '.ino':
            dst = Path('04_CAD_And_Firmware') / rel
        elif p.suffix.lower() in {'.md', '.pdf', '.txt', '.csv'} and any(s in p.name.lower() for s in ('assembly', 'fabricat', 'hardware_spec', 'bill_of_material', 'bom', 'material_list', 'reproducib')):
            dst = Path('04_CAD_And_Firmware') / rel
        else:
            continue
        if str(dst) not in yield_seen:
            yield_seen.add(str(dst)); yield p, dst


def required_checks(root, selected):
    chosen = [str(x[1]).lower() for x in selected]
    def has(snippet): return any(snippet in p for p in chosen)
    def exists(rel): return (root/rel).exists()
    tests = [
        ('Model source Python', any('03_source_code_and_data/02_modeling/model/' in x and x.endswith('.py') for x in chosen)),
        ('v21 full-cycle geometry CSV', has('v21_full_cycle_geometry.csv')),
        ('v21 full-cycle summary CSV', has('v21_full_cycle_summary.csv')),
        ('v0.22-v0.24 model audits', any('v24' in x for x in chosen) and any('v22' in x for x in chosen)),
        ('Obstacle v0.7 geometry CSV', has('v07_node_geometry.csv')),
        ('Obstacle v0.7 motion summary', has('v07_motion_summary.json')),
        ('3-condition preliminary measurement CSV', has('three_condition_preliminary_results.csv')),
        ('Three original condition videos present on source Mac', all(any((root/'03_Experimental_Validation/02_Experimental_Data'/f'Condition_0{i}').glob('*.[Mm][Oo][Vv]')) for i in (1,2,3))),
        ('Three videos included in this package', all(any(f'condition_0{i}/' in x and x.endswith(('.mov','.mp4')) for x in chosen) for i in (1,2,3))),
        ('Website HTML', has('06_website_source/site/index.html')),
        ('Website JavaScript', any(x.startswith('06_website_source/site/') and x.endswith('.js') for x in chosen)),
        ('Report PDF', any(x.startswith('01_reports/') and x.endswith('.pdf') for x in chosen)),
        ('Report LaTeX', any(x.startswith('01_reports/') and x.endswith('.tex') for x in chosen)),
        ('Presentation PPTX', any(x.startswith('02_presentation/') and x.endswith('.pptx') for x in chosen)),
        ('Firmware INO', any(x.startswith('04_cad_and_firmware/') and x.endswith('.ino') for x in chosen)),
        ('CAD/STL', any(x.startswith('04_cad_and_firmware/') and x.endswith(tuple(CAD_EXT)) for x in chosen)),
    ]
    return tests


def markdown_report(root, checks, chosen, include_videos):
    missing = [label for label, ok in checks if not ok]
    checklist_lines = ''.join('- ' + ('[x]' if ok else '[ ]') + ' ' + label + '\n' for label, ok in checks)
    missing_lines = ('Nothing missing in presence scan; inspect semantics and correctness manually.' if not missing else ''.join('- ' + label + '\n' for label in missing))
    return f'''# ME 696 — Reproducibility and final submission manifest

Generated: {datetime.now().astimezone().isoformat(timespec='seconds')}

Source: `{root}`. Output is a **copy**; the original project is unchanged.

## Rubric deliverables

- Report PDF and editable LaTeX; presentation PPTX and PDF
- Modeling source, parameter assumptions and numerical outputs
- Obstacle-contact source and quantitative negative traversal result
- Actual hardware CAD/STLs and controller firmware
- Experimental conditions, calibration, comparisons, and videos (when selected)
- Website source. **Supply an actual publicly reachable URL separately.**

## Automated file-presence checks

{checklist_lines}

## Reproduction guidance

1. Model environment: install Python `numpy`, `scipy`, and `matplotlib` in an isolated environment; confirm the baseline scripts and their own READMEs before executing.
2. Reference model output: `03_Source_Code_And_Data/02_Modeling/results/v21_full_cycle_geometry.csv` (428 baseline states when present).
3. Obstacle report: `03_Source_Code_And_Data/04_Obstacle_Traversal/results/v07_geometry/v07_motion_summary.json` (306 states, not a traversal success).
4. Website: `cd 06_Website_Source/site && python3 -m http.server 8000`; browse `http://localhost:8000`.
5. Hardware: see included actual CAD and `.ino` files; reconcile revisions with as-built assembly.
6. Experiment recordings: three conditions use command pulses 1625, 1650, 1700 µs; calibration estimates approximately 6.0, 8.57, 14.74 RPM respectively.

## Known limitations — include in presentation and report

- Flat-ground quasi-static model predicts approximately +4.172 mm COM X over 360°; **not validated against a matched physical COM measurement**.
- Preliminary video projected-displacement proxies are affected by camera motion/perspective and differ from a signed COM-X metric; do not report matched percentage errors from them.
- Required h >= 10t = 1.850 mm obstacle traversal was **not achieved**. v0.7 shows only +0.219 mm COM X and +0.071 mm COM Z in 164.75°–180° and no full crossing.
- Numerical refinement/error and graduate-level quantified experimental prediction-accuracy improvement are not certified.
- Website replays computed states; it is not an online physics solver that recomputes parameters.

## Website URL and author verification

Public URL: **[REPLACE WITH ACTUAL DEPLOYED WEBSITE URL]**
Presenter(s) and affiliation: **[VERIFY / EDIT]**

## Remaining verification items

{missing_lines}

**Files omitted by default:** raw MOV/MP4 recordings ({'included' if include_videos else 'excluded in this lightweight package'}); personal backup trees and compiled Python caches. Use `--include-videos` to create a full package.

Consult `MANIFEST_SHA256.csv` for a reproducible inventory of every included file.
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--project', type=Path, default=Path.home()/'Documents/ME696_Final_Project')
    ap.add_argument('--include-videos', action='store_true', help='Include original large experimental videos')
    ap.add_argument('--zip', action='store_true', help='Also create a ZIP next to the created folder')
    args = ap.parse_args()
    root=args.project.expanduser().resolve()
    if not root.is_dir(): ap.error(f'Project directory missing: {root}')
    out_root=root/'08_Final_Submission'; out_root.mkdir(exist_ok=True)
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
    out=out_root/f'ME696_Submission_{stamp}'
    out.mkdir()
    selected=list(select_files(root, 'main', args.include_videos))
    if not selected:
        print('No recognized deliverables found. Check --project path.', file=sys.stderr); sys.exit(2)
    copied=[]
    for src, rel in selected:
        dst=out/rel; dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        copied.append({'path':rel.as_posix(), 'bytes':dst.stat().st_size, 'sha256':sha256(dst), 'source':str(src.relative_to(root))})
    with (out/'MANIFEST_SHA256.csv').open('w',newline='') as f:
        w=csv.DictWriter(f, fieldnames=('path','bytes','sha256','source')); w.writeheader(); w.writerows(copied)
    checks=required_checks(root,selected)
    (out/'README_SUBMISSION.md').write_text(markdown_report(root, checks, selected, args.include_videos))
    (out/'AUDIT_CHECKLIST.json').write_text(json.dumps({'created':datetime.now().isoformat(),'files':len(copied),'total_bytes':sum(x['bytes'] for x in copied),'checks':[{'item':l,'present':b} for l,b in checks]},indent=2))
    print(f'CREATED: {out}\nFiles: {len(copied)} | Size: {sum(x["bytes"] for x in copied)/1e6:.1f} MB')
    for label,ok in checks: print(('PASS' if ok else 'CHECK')+': '+label)
    if args.zip:
        zpath=out.with_suffix('.zip')
        with zipfile.ZipFile(zpath,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=3,allowZip64=True) as z:
            for path in sorted(walk_files(out)):
                z.write(path,path.relative_to(out.parent))
        print(f'ZIP: {zpath} ({zpath.stat().st_size/1e6:.1f} MB)')
    print(f'REVIEW: {out / "README_SUBMISSION.md"}')

if __name__=='__main__': main()
