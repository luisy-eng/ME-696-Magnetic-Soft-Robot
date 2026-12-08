#!/usr/bin/env python3
"""Insert original project media into a copy of the final ME696 slides."""
from pathlib import Path
import argparse
from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.dml.color import RGBColor
from PIL import Image, ImageOps
from tempfile import TemporaryDirectory

p=argparse.ArgumentParser()
p.add_argument('--repo', type=Path, default=Path.home()/'Documents/ME696_Deploy')
p.add_argument('--research', type=Path, default=Path.home()/'Documents/ME696_Final_Project')
p.add_argument('--deck', type=Path, default=Path(__file__).with_name('ME696_Final_Presentation_v04.pptx'))
a=p.parse_args(); prs=Presentation(a.deck)
if len(prs.slides)!=18: raise SystemExit('Unexpected deck version; expected 18 slides.')
assets=a.repo/'05_Website/site/assets'
def find(name, rel):
    for f in (assets/name, a.repo/rel, a.research/rel):
        if f.is_file():return f
    return None
stage=find('stage-front.jpg','01_System/02_Assembly_Photos/10_XY_Stage_Front_View.jpg')
top=find('system-top.jpg','01_System/02_Assembly_Photos/11_Complete_System_Top_View.jpg')
cad=find('cad-assembled.png','01_System/05_CAD_Files/Assembly_Images/02_XY_Stage_Assembled.png')
flat=find('strip-flat.jpg','01_System/02_Assembly_Photos/01_Magnetic_Strip_Extended.jpg')
curled=find('strip-curled.jpg','01_System/02_Assembly_Photos/02_Magnetic_Strip_Curled.jpg')
traversal=find('traversal.png','04_Obstacle_Traversal/figures/v25_final_settling/v25_traversal.png')
def remove(s):
    # The original schematic/plot is the only picture on these slides.
    for shape in list(s.shapes):
        if shape.shape_type==13:
            el=shape._element; el.getparent().remove(el)
def caption(s, old, new):
    for shape in s.shapes:
        if shape.has_text_frame and old in shape.text:
            for para in shape.text_frame.paragraphs:
                for run in para.runs:
                    if old in run.text: run.text=run.text.replace(old,new)
            return
    raise RuntimeError('Expected caption not found: '+old)
def place(s, path, x,y,w,h,tmp):
    with Image.open(path) as im:
        im=ImageOps.exif_transpose(im).convert('RGB'); im.thumbnail((1800,1800)); f=Path(tmp)/(path.stem+'.jpg'); im.save(f,quality=90)
        scale=min(w/im.width,h/im.height); ww=im.width*scale; hh=im.height*scale
    s.shapes.add_picture(str(f), Inches(x+(w-ww)/2), Inches(y+(h-hh)/2), Inches(ww), Inches(hh))
with TemporaryDirectory() as tmp:
    if stage and (cad or top):
        s=prs.slides[2]; remove(s)
        place(s,stage,.85,2.55,3.5,3.35,tmp)
        place(s,cad or top,4.45,2.55,3.45,3.35,tmp)
        caption(s,'CONCEPTUAL APPARATUS DIAGRAM • NOT TO SCALE','ACTUAL ASSEMBLY PHOTO  /  '+('CAD DESIGN' if cad else 'TOP VIEW'))
        print('Slide 3: original stage photo and '+('CAD' if cad else 'top photo'))
    else: print('Slide 3: original images not found; retaining labeled schematic.')
    if traversal:
        s=prs.slides[9];remove(s);place(s,traversal,.82,2.49,7.55,3.51,tmp)
        caption(s,'LOGGED CENTER-OF-MASS COORDINATES • 200 ms RUN','ACTUAL SAVED SOLVER FIGURE • 200 ms RUN')
        print('Slide 10: original full-body traversal figure')
    else: print('Slide 10: original traversal figure not found; retaining verified plot.')
    out=a.deck.with_name(a.deck.stem+'_with_evidence.pptx');prs.save(out)
print('Saved:',out)
