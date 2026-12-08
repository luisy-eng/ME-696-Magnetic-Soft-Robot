#!/usr/bin/env python3
"""Serve existing project homepage plus v3.0 simulator on one origin."""
import os, sys, mimetypes, json, threading, time, subprocess
from pathlib import Path
from urllib.parse import urlsplit
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'04_Obstacle_Traversal/simulator'))
import server as sim
SITE=ROOT/'05_Website/site'
LIVE=os.environ.get('ME696_ENABLE_LIVE','0')=='1'
# Static files explicitly allowed; never expose repository or raw logs.
STATIC={'/': 'index.html','/index.html':'index.html','/style.css':'style.css','/sim.js':'sim.js','/model_states.json':'model_states.json','/obstacle_states.json':'obstacle_states.json','/favicon.svg':'favicon.svg','/favicon.ico':'favicon.ico'}
# BEGIN V32 ASSETS
STATIC.update({'/assets/system-top.jpg': 'assets/system-top.jpg', '/assets/strip-flat.jpg': 'assets/strip-flat.jpg', '/assets/strip-curled.jpg': 'assets/strip-curled.jpg', '/assets/cad-exploded.png': 'assets/cad-exploded.png', '/assets/cad-assembled.png': 'assets/cad-assembled.png', '/assets/stage-front.jpg': 'assets/stage-front.jpg', '/assets/wiring.jpg': 'assets/wiring.jpg', '/assets/speed-calibration.png': 'assets/speed-calibration.png', '/assets/traversal.png': 'assets/traversal.png', '/assets/calibration.mp4': 'assets/calibration.mp4', '/assets/curling.mp4': 'assets/curling.mp4', '/assets/rolling.mp4': 'assets/rolling.mp4', '/assets/c01.mp4': 'assets/c01.mp4', '/assets/c02.mp4': 'assets/c02.mp4', '/assets/c03.mp4': 'assets/c03.mp4'})
# END V32 ASSETS
class Handler(sim.Handler):
    def file(self,p):
        if not p.is_file(): return self.reply({'error':'Not found'},404)
        b=p.read_bytes(); self.send_response(200);self.send_header('Content-Type',mimetypes.guess_type(str(p))[0] or 'application/octet-stream');self.send_header('Content-Length',str(len(b)));self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(b)
    def do_GET(self):
        self.path=urlsplit(self.path).path
        if self.path in STATIC:return self.file(SITE/STATIC[self.path])
        if self.path in ('/simulator','/simulator/'):
            return self.file(sim.HERE/'index.html')
        if self.path.startswith('/api/'):return super().do_GET()
        return self.reply({'error':'Not found'},404)
    def do_POST(self):
        if not LIVE:return self.reply({'error':'Hosted custom calculations are disabled; reference playback is available. Run locally for custom calculations.'},403)
        # Require explicit JSON request and a finite positive body size.
        try:
            n=int(self.headers.get('Content-Length','0'))
            if not 0<n<=8192 or self.headers.get_content_type()!='application/json':raise ValueError()
        except ValueError:return self.reply({'error':'Invalid request'},400)
        return super().do_POST()
if __name__=='__main__':
    host=os.environ.get('HOST','127.0.0.1');port=int(os.environ.get('PORT','8765'))
    print(f'ME696 website: http://{host}:{port} | live calculations: {LIVE}',flush=True)
    sim.ThreadingHTTPServer((host,port),Handler).serve_forever()
