#!/usr/bin/env python3
"""Run from the clean repository. Preserves original homepage in a local backup."""
from pathlib import Path
import re, shutil
root=Path.cwd(); site=root/'05_Website/site'; sim=root/'04_Obstacle_Traversal/simulator'
p=site/'index.html'; original=p.read_text(); marker='id="dynamic-traversal"'
if marker not in original:
    backup=root/'.local_backup'; backup.mkdir(exist_ok=True)
    shutil.copy2(p,backup/'website_index.html')
    s=original.replace('complete h ≥ 10t obstacle traversal remain unverified.', 'physical validation remains incomplete; dynamic numerical traversal of a 10-thickness obstacle is demonstrated in v2.5.')
    s=s.replace('Result:</strong> traversal NOT demonstrated.', 'Legacy v0.7 result:</strong> traversal NOT demonstrated.')
    s=s.replace('<section id="experiments">','''<section id="dynamic-traversal"><h2>Dynamic obstacle traversal — v2.5 / v3.0</h2><div class="card"><p>Our planar magnetoelastic dynamics model predicts collision-free crossing of a 1.85 mm high, 1 mm wide obstacle with a 1.8 mm initial gap. Three tested numerical resolutions achieve sampled crossing and far-side ground contact. The 200 ms reference case reaches a nearly stationary center of mass beyond the obstacle.</p><p><strong>Reference:</strong> 16.5 mT ideal uniform field; harmonic magnetization; 162° instantaneous switch; field off at 37 ms. Peak COM rise 6.251 mm; sampled clearance lower bound 0.649 mm; first far-side ground contact 69.436 ms.</p><p><a href="/simulator/" target="_blank" rel="noopener">Open interactive physics simulator</a></p><iframe title="Dynamic magnetoelastic simulator" src="/simulator/" loading="lazy" style="width:100%;height:950px;border:1px solid #888;border-radius:8px"></iframe><p class="note">Numerical result, not a physical obstacle experiment. Clearance and crossing times remain resolution-sensitive; material and contact models are uncalibrated, and rapid uniform-field actuation has not been demonstrated with the supplied permanent magnet. The 3D view displays planar dynamics.</p></div></section><section id="experiments">''',1)
    s=s.replace('<a href="#experiments">','<a href="#dynamic-traversal">Dynamic traversal</a><a href="#experiments">',1)
    # Raw videos are not in the deployment copy. Do not expose broken links.
    s=re.sub(r'<a href="assets/[^\"]+\.MOV">(.*?)</a>',lambda m:m.group(1).replace(' (add file)',' — local raw recording'),s)
    p.write_text(s)
ignore=root/'.gitignore'; txt=ignore.read_text() if ignore.exists() else ''
if '.local_backup/' not in txt: ignore.write_text(txt+'\n# Local website backup\n.local_backup/\n')
(root/'.python-version').write_text('3.11.5\n')
print('Homepage prepared. Original retained in .local_backup/.')
