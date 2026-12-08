#!/usr/bin/env python3
"""Copy actual local evidence into report and rebuild with pdflatex; original project unchanged."""
import argparse
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--project', type=Path, default=HERE.parents[1], help='Root of ME696_Deploy')
parser.add_argument('--original', type=Path, default=Path.home()/'Documents/ME696_Final_Project', help='Original research workspace')
args = parser.parse_args()
files = {
    '01_System/02_Assembly_Photos/11_Complete_System_Top_View.jpg': 'system_photo.jpg',
    '01_System/05_CAD_Files/Assembly_Images/02_XY_Stage_Assembled.png': 'stage_cad.png',
    '04_Obstacle_Traversal/figures/v25_final_settling/v25_traversal.png': 'traversal_actual.png',
}
found = {}
for source, target in files.items():
    paths = [root.expanduser()/source for root in (args.project, args.original)]
    p = next((x for x in paths if x.is_file() and x.stat().st_size), None)
    if p is None:
        raise SystemExit(f'Missing actual evidence: {source}. Existing PDF has not changed.')
    found[target] = p
for target, source in found.items():
    shutil.copy2(source, HERE/'figures'/target)
    print(f'COPIED: {target} <- {source}', flush=True)
if not shutil.which('pdflatex'):
    raise SystemExit('Evidence copied. pdflatex not found; compile main.tex in Overleaf or install a LaTeX distribution. Existing PDF has not changed.')
with tempfile.TemporaryDirectory() as d:
    for _ in range(2):
        cmd = ['pdflatex','-interaction=nonstopmode','-halt-on-error',f'-output-directory={d}','main.tex']
        res = subprocess.run(cmd,cwd=HERE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        if res.returncode:
            print(res.stdout[-5000:]);raise SystemExit('Compilation failed; existing PDF retained.')
    pdf=Path(d)/'main.pdf'
    if not pdf.is_file():raise SystemExit('No PDF produced; existing PDF retained.')
    dst=HERE/'ME696_Final_Report_IEEE_v03.pdf'
    shutil.copy2(pdf,dst)
    print(f'BUILT: {dst}')
    if shutil.which('pdfinfo'):
        info=subprocess.check_output(['pdfinfo',str(dst)],text=True)
        print(next((line for line in info.splitlines() if line.startswith('Pages:')), ''))
