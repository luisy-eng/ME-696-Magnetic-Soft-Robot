#!/usr/bin/env python3
"""Add final academic context without replacing v3.2 media or viewers."""
from pathlib import Path
from html.parser import HTMLParser
from urllib.parse import urlsplit, unquote
import argparse, re, shutil, sys
p=argparse.ArgumentParser(); p.add_argument('--repo',type=Path,default=Path.home()/'Documents/ME696_Deploy'); p.add_argument('--audit-only',action='store_true'); a=p.parse_args()
root=a.repo.resolve(); site=root/'05_Website/site'; page=site/'index.html'; old=page.read_text(); html=old
if '__LEGACY_VIEWER__' in old or not all(f'id="{x}"' in old for x in ('design','fabrication','model','experiments','comparison','dynamic-traversal')): sys.exit('Install v3.2 first; no changes made.')
def insert(section, content):
    global html
    if f'id="{section}"' not in html: raise ValueError(section)
    pos=html.index('</section>',html.index(f'id="{section}"')); html=html[:pos]+content+html[pos:]
def add(id, section, body):
    if f'id="{id}"' not in html: insert(section,f'\n<div class="card" id="{id}">{body}</div>\n')
if not a.audit_only:
    add('objectives','design','''<h3>What are we trying to achieve?</h3><ol class="steps"><li>Build a machine that moves a tiny soft robot using magnets.</li><li>Observe bending and movement, then compare measurements with physics.</li><li>Explore a jump over a wall ten times the strip thickness using a computer model.</li></ol><p><strong>Provided:</strong> magnetic strip and course hardware. <strong>My work:</strong> actuator assembly, CAD adaptation, control, measurements, modeling and website.</p>''')
    svg='''<svg viewBox="0 0 680 390" role="img" aria-label="Published magnetic strip fabrication: mix, cast and cut, wrap and magnetize, release" style="width:100%;max-width:680px;height:auto;background:#eef5f6;border-radius:12px" xmlns="http://www.w3.org/2000/svg"><defs><marker id="fa33" markerWidth="7" markerHeight="7" refX="6" refY="3" orient="auto"><path d="M0 0L6 3L0 6Z" fill="#087f75"/></marker></defs><g font-family="system-ui,sans-serif" fill="#17334a" font-size="16"><g fill="white" stroke="#c4d4dd"><rect x="12" y="12" width="320" height="172" rx="10"/><rect x="348" y="12" width="320" height="172" rx="10"/><rect x="12" y="202" width="320" height="172" rx="10"/><rect x="348" y="202" width="320" height="172" rx="10"/></g><g font-weight="700"><text x="30" y="39">1. Mix equal masses</text><text x="366" y="39">2. Cast, cure and laser-cut</text><text x="30" y="230">3. Wrap and magnetize</text><text x="366" y="230">4. Release the strip</text></g><path d="M100 62L112 138Q172 156 232 138L244 62" fill="#b9dadd" stroke="#416475" stroke-width="3"/><path d="M195 52L171 123" stroke="#597082" stroke-width="6" stroke-linecap="round"/>'''
    for i in range(30): svg+=f'<circle cx="{119+(i*29)%103}" cy="{80+(i*17)%55}" r="3" fill="#475569"/>'
    svg+='''<text x="172" y="168" text-anchor="middle" font-size="13">Ecoflex + NdFeB particles (1:1)</text><path d="M384 112L523 74L632 112L493 150Z" fill="#90a7b6"/><path d="M399 106L523 77L614 107L490 135Z" fill="#b9dadd" stroke="#416475"/><path d="M463 101L544 82L566 91L485 110Z" fill="none" stroke="#dc6c48" stroke-dasharray="4 3" stroke-width="2"/><path d="M548 52L535 86" stroke="#dc6c48" stroke-width="2"/><text x="508" y="168" text-anchor="middle" font-size="13">185 µm film on acrylic</text><circle cx="172" cy="292" r="37" fill="#dce8ee" stroke="#6a8b9b" stroke-width="2"/><circle cx="172" cy="292" r="42" fill="none" stroke="#41596d" stroke-width="7"/>'''
    for x in (90,130,170,210,250): svg+=f'<path d="M{x} 244V337" stroke="#087f75" opacity=".75" stroke-width="1.7" marker-end="url(#fa33)"/>'
    svg+='''<text x="172" y="358" text-anchor="middle" font-size="13">Glass rod · 1.65 T uniform field</text><rect x="378" y="278" width="260" height="23" rx="4" fill="#a4b5c0"/>'''
    for i in range(9): svg+=f'<g transform="translate({390+i*29} 289) rotate({45+i*40})"><path d="M-10 0H10" stroke="#087f75" stroke-width="2" marker-end="url(#fa33)"/></g>'
    svg+='''<text x="508" y="340" text-anchor="middle" font-size="13">Magnetic directions vary along length</text><text x="508" y="358" text-anchor="middle" font-size="13">Reference phase: 45°</text></g></svg>'''
    add('sample-fabrication','fabrication','''<h3>How the magnetic strip was made (published method)</h3><p>The supplied strip was not manufactured by me. Hu et al. describe the following process in Supplementary Section S1A.</p><figure>'''+svg+'''<figcaption>AI-assisted schematic, not to scale; based on Hu et al. (2018), Supplementary S1A and Fig. S1. The arrows illustrate magnetic directions, not measured directions in my sample.</figcaption></figure><ol class="steps"><li>Mix Ecoflex 00-10 silicone and NdFeB magnetic particles (about 5 µm diameter) in equal masses.</li><li>Cast a 185 µm film on acrylic, cure with heat, then laser-cut and remove the strip.</li><li>Wrap the strip around a glass rod of circumference 3.7 mm. Apply a uniform 1.65 T magnetizing field with the rod oriented for the desired phase.</li><li>Release the strip. Its stored magnetic directions vary along its length; the reference phase is 45°.</li></ol><p class="hint">The 1.65 T field programs the material during fabrication; the much smaller 16.5 mT field in the jump model moves it afterward.</p>''')
    if 'id="tools-materials"' not in html: add('tools-materials','fabrication','''<h3>Tools, materials &amp; software</h3><p><strong>Fabrication:</strong> calipers, Bambu Lab 3D printer, PLA, acrylic, sample holder.</p><p><strong>Electronics:</strong> Arduino Uno, two positioning servos, INJORA rotation servo, N52 magnet, DC supply, wiring.</p><p><strong>Computing:</strong> Autodesk Fusion, Python (NumPy, SciPy, Matplotlib), Terminal, LaTeX, Git, GitHub, HTML/CSS/JavaScript, Render, FFmpeg and ChatGPT. Phone camera for experiment recordings.</p>''')
    add('development-history','model','''<details><summary>How the model improved</summary><ol class="steps"><li>Static bending: calculate balanced shapes.</li><li>Rolling: approximate contact changes on flat ground.</li><li>Obstacle contact: early model failed to cross the wall.</li><li>Dynamic model: calculate acceleration and impact instead of prescribing a path.</li><li>Jump: increasing the starting gap from 1.1 to 1.8 mm avoided early collision in the tested case.</li><li>Check resolution: three tested settings crossed, but exact clearance varied.</li></ol><p>Read the source and saved runs in the repository for the full history.</p></details>''')
    add('hardware-feasibility','comparison','''<h3>Can the real machine do the same thing?</h3><div class="scroll"><table><thead><tr><th>Behavior</th><th>Physical prototype</th><th>Computer model</th></tr></thead><tbody><tr><td>Curling and movement</td><td>Observed</td><td>Calculated shapes and motion</td></tr><tr><td>Controlled steering</td><td>Not independently quantified</td><td>Flat-ground candidate motion</td></tr><tr><td>Rapid 162° field switch</td><td>Not demonstrated</td><td>Ideal instantaneous switch</td></tr><tr><td>Wall crossing</td><td>Not tested</td><td>Sampled collision-free jump</td></tr><tr><td>Gradient lift</td><td>Not tested</td><td>Ideal feedback equilibrium sequence</td></tr></tbody></table></div><p>The supplied rotating cube magnet changes the field slowly and nonuniformly. The jump needs a rapid, approximately uniform field change. At 14.74 RPM, turning the rotor 162° takes about 1.83 s at its measured average speed, far longer than the ideal instantaneous switch. Rotor angle is not a direct measurement of local field angle. The proposed actuation is therefore not demonstrated feasible with the supplied hardware; a fast controlled coil system would be a candidate for future tests.</p>''')
    add('conclusion','comparison','''<h3>What did we learn?</h3><p>Magnets can bend and move a soft strip without an onboard motor. The model predicts a complete jump over a 1.85 mm wall, but this is not a real-world obstacle test. A larger starting gap preserved forward motion in the tested simulations.</p><p><strong>Next steps:</strong> record fixed-camera, phase-matched center-of-mass motion and deformation at three conditions; measure material stiffness and friction; test faster fields and improve numerical contact. Matched quantitative errors and graduate-level accuracy improvement are not established. The public viewer replays calculated cases; custom physics input requires the local solver.</p>''')
    glossary=[('Actuation','Using a force to make something move.'),('Magnetization','Stored magnetic strength and direction in a material.'),('Torque','A twisting effect.'),('Elasticity','A material’s tendency to return toward its original shape.'),('Center of mass (COM)','The balance point of the robot.'),('Quasi-static','A series of balanced shapes without timed motion.'),('Dynamics','How forces change motion over time.'),('Field gradient','How the magnetic field changes with location.'),('Numerical convergence','Checking whether finer calculations approach the same answer.'),('Validation','Checking predictions against real measurements.'),('µs / ms / mT','Microseconds / milliseconds / millitesla.')]
    add('glossary','model','<h3>Quick glossary</h3>'+''.join(f'<details><summary>{k}</summary><p>{v}</p></details>' for k,v in glossary))
    repo='https://github.com/luisy-eng/ME-696-Magnetic-Soft-Robot'
    resources=[('CAD and printed parts','tree','01_System/05_CAD_Files'),('Hardware specifications','blob','01_System/06_Hardware_Specifications.csv'),('Arduino firmware','tree','01_System/04_Arduino_Controller'),('Physics code','tree','04_Obstacle_Traversal/model'),('Successful jump data','tree','04_Obstacle_Traversal/results/v25_final_settling'),('Experimental measurements','tree','03_Experimental_Validation/05_Quantitative_Comparison'),('Experimental report','blob','03_Experimental_Validation/07_Reports/Experimental_Validation_Report.pdf'),('Model parameters','blob','02_Modeling/Parameters.md')]
    if 'id="resources-v33"' not in html:
        content='<section id="resources-v33"><h2>Project resources</h2><div class="card"><p>Open individual files on GitHub or download the current repository as a ZIP.</p><ul>'+''.join(f'<li><a href="{repo}/{kind}/main/{path}">{label}</a></li>' for label,kind,path in resources)+f'<li><a href="{repo}/archive/refs/heads/main.zip">Download source repository (ZIP)</a></li></ul><p>Original research videos are retained locally; compressed viewing copies are on this site. Presentation and final report are separate deliverables being updated.</p></div></section>'
        html=html.replace('</main>',content+'</main>',1)
    if 'id="acknowledgments"' not in html: html=html.replace('</main>','<section id="acknowledgments"><h2>Acknowledgments &amp; AI Disclosure</h2><div class="card"><p>Individual project by Luis Hernandez. OpenAI ChatGPT assisted with modeling, code, design discussions, data analysis, website and documentation. I performed assembly, experiments, local testing and deployment, and retain responsibility for the conclusions. AI is not independent validation.</p></div></section></main>',1)
    if 'id="ai-reflection-v33"' not in html:
        insert('acknowledgments','''<div class="card" id="ai-reflection-v33"><h3>How I checked AI-assisted work</h3><p>Selected interactions (task descriptions paraphrased, not verbatim transcripts).</p><div class="scroll"><table><thead><tr><th>Task / prompt intent</th><th>Issue found</th><th>Check or revision</th></tr></thead><tbody><tr><td>Track the robot in phone video</td><td>Camera motion distorted estimates</td><td>Reviewed frames, attempted registration and labeled results uncertain.</td></tr><tr><td>Model obstacle traversal</td><td>Balanced poses did not prove crossing</td><td>Built timed dynamics and checked entire-body clearance and landing.</td></tr><tr><td>Improve the jump</td><td>Early obstacle contact reduced forward movement</td><td>Tested two gaps and obstacle widths; retained failed runs.</td></tr><tr><td>Check numerical accuracy</td><td>Clearance and crossing time changed with resolution</td><td>Compared 12 and 24 segments and smaller time steps; avoided a convergence claim.</td></tr><tr><td>Deploy the simulator</td><td>Old files and incompatible startup configuration</td><td>Ran local tests, retained the startup interface and cleaned Git tracking.</td></tr></tbody></table></div><p><strong>Reflection:</strong> AI helped develop and debug models quickly, but a plausible animation or number is not proof. Physical reasoning, source checks and reproducible tests mattered more than the initial answer. The fabrication schematic is labeled AI-assisted.</p></div>''')
    html=html.replace('<p><strong>Individual contributions:</strong>','<p><strong>Individual contributions:</strong>',1)
    # Add actual hero image using an existing, already-published asset.
    if 'id="overview-photo-v33"' not in html:
        marker='<section class="card"><p class="tag">Project at a glance</p>'
        if marker in html: html=html.replace(marker,marker+'<figure id="overview-photo-v33"><img src="assets/system-top.jpg" alt="Actual completed magnetic robot apparatus" loading="eager"><figcaption>Actual assembled system.</figcaption></figure>',1)
    if 'href="#acknowledgments"' not in html: html=html.replace('</nav>','<a href="#acknowledgments">AI disclosure</a></nav>',1)
class Audit(HTMLParser):
    def __init__(self): super().__init__(); self.ids=[]; self.links=[]
    def handle_starttag(self,tag,attrs):
        d=dict(attrs)
        if 'id' in d:self.ids.append(d['id'])
        for key in ('src','href'):
            if key in d:self.links.append((tag,d[key]))
au=Audit(); au.feed(html); errors=[]
for i in set(au.ids):
    if au.ids.count(i)>1:errors.append('Duplicate id: '+i)
for tag,url in au.links:
    u=urlsplit(url)
    if u.scheme or u.netloc:
        prefix='https://github.com/luisy-eng/ME-696-Magnetic-Soft-Robot/'
        if url.startswith(prefix):
            m=re.match(r'(?:blob|tree)/main/(.+)',url[len(prefix):]);
            if m and not (root/unquote(m.group(1))).exists():errors.append('Missing repository resource: '+url)
        continue
    if url.startswith('#'):
        if u.fragment not in au.ids:errors.append('Missing anchor: '+url)
    elif u.path.rstrip('/')=='/simulator':
        if not (root/'04_Obstacle_Traversal/simulator/index.html').is_file():errors.append('Missing simulator')
    elif u.path:
        f=site/unquote(u.path.lstrip('/'))
        if not f.is_file() or f.stat().st_size==0:errors.append('Missing or empty asset: '+url)
for x in ('__LEGACY_VIEWER__','class="todo"','[Add '):
    if x in html:errors.append('Unresolved placeholder: '+x)
for x in ('viewer','angle','az','el','scene','play','reset','source','metric-dx','dynamic-traversal'):
    if x not in au.ids:errors.append('Missing viewer control: '+x)
if errors:sys.exit('\n'.join(sorted(set(errors)))+'\nAudit failed; homepage unchanged.')
if not a.audit_only:
    backup=root/'.local_backup/v33';backup.mkdir(parents=True,exist_ok=True)
    if not (backup/'index.html').exists():shutil.copy2(page,backup/'index.html')
    page.write_text(html)
print('PASS: local HTML anchors, media, repository resource paths and viewer controls.')
print('PASS: no known content placeholders. Public HTTP and browser checks still required.')
