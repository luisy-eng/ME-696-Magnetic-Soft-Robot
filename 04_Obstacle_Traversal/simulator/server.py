#!/usr/bin/env python3
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
from pathlib import Path
import json,subprocess,sys,threading,uuid,os,math
HERE=Path(__file__).resolve().parent; ROOT=HERE.parent; RESULTS=ROOT/'results'; FIGURES=ROOT/'figures'
REFS=['v25_final_settling','v25_gap18','v25_final_dt2','v25_final_N24','v25_traversal','v25_narrow']; jobs={}; lock=threading.Lock()
DEFAULT={'field_mt':16.5,'phase_deg':45,'switch_deg':162,'profile':'harmonic','gap_mm':1.8,'height_mm':1.85,'width_mm':1.,'field_off_ms':37,'duration':.2,'segments':12,'dt':4e-6,'mu':.35}
LIMITS={'field_mt':(5,30),'phase_deg':(-180,180),'switch_deg':(0,180),'gap_mm':(.1,5),'height_mm':(1.85,5),'width_mm':(.2,3),'field_off_ms':(0,200),'duration':(.02,.25),'mu':(0,1)}
def validate(data):
    a=dict(DEFAULT);a.update({k:v for k,v in data.items() if k in a})
    for k,(lo,hi) in LIMITS.items():
        a[k]=float(a[k]);assert math.isfinite(a[k]) and lo<=a[k]<=hi,k
    assert a['profile'] in ('harmonic','uniform'),'profile'
    assert a['segments'] in (12,24),'segments';a['segments']=int(a['segments']);a['dt']=float(a['dt']);assert a['dt'] in (4e-6,2e-6,1e-6) and (a['segments']==12 or a['dt']<=1e-6),'dt';return a
def available():return [r for r in REFS if (RESULTS/r/'v25_trajectory.json').is_file() and (RESULTS/r/'v25_summary.json').is_file()]
def worker(id,a):
    out=RESULTS/id;fig=FIGURES/id;out.mkdir(parents=True,exist_ok=True);cmd=[sys.executable,'-u',str(HERE/'solver_v30.py'),'--out',str(out),'--figures',str(fig)]
    for k,v in a.items():cmd.extend(['--'+k.replace('_','-'),str(v)])
    try:
        env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1');p=subprocess.Popen(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,env=env)
        with (out/'run.log').open('w') as f:
            for line in p.stdout:
                f.write(line);f.flush();jobs[id]['last']=line.strip()[:500] if '%' in line or 'INITIAL' in line else jobs[id]['last']
        code=p.wait();jobs[id].update(state='done' if code==0 else 'failed',last=jobs[id]['last'] if code==0 else (out/'run.log').read_text()[-1800:])
    except Exception as e:jobs[id].update(state='failed',last=str(e))
class Handler(BaseHTTPRequestHandler):
    def reply(self,obj,status=200):
        b=json.dumps(obj,allow_nan=False).encode();self.send_response(status);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(b)));self.end_headers();self.wfile.write(b)
    def do_GET(self):
        try:
            if self.path=='/':
                b=(HERE/'index.html').read_bytes();self.send_response(200);self.send_header('Content-Type','text/html; charset=utf-8');self.end_headers();self.wfile.write(b);return
            if self.path=='/api/refs':return self.reply({'refs':available(),'defaults':DEFAULT})
            if self.path.startswith('/api/status/'):return self.reply(jobs[self.path.split('/')[-1]])
            if self.path.startswith('/api/result/'):
                r=self.path.split('/')[-1];assert r in available() or (r in jobs and jobs[r]['state']=='done');d=RESULTS/r;s=json.loads((d/'v25_summary.json').read_text());p=json.loads((d/'v25_trajectory.json').read_text());return self.reply({'id':r,'summary':s,'poses':p})
            self.reply({'error':'Not found'},404)
        except Exception as e:self.reply({'error':str(e)},400)
    def do_POST(self):
        try:
            assert self.path=='/api/run';assert int(self.headers.get('Content-Length',0))<=8192;a=validate(json.loads(self.rfile.read(int(self.headers['Content-Length']))))
            with lock:
                if any(j['state']=='running' for j in jobs.values()):return self.reply({'error':'A calculation is already running'},409)
                id='v30_'+uuid.uuid4().hex[:12];jobs[id]={'state':'running','last':'Initializing equilibrium','params':a};threading.Thread(target=worker,args=(id,a),daemon=True).start()
            self.reply({'id':id},202)
        except Exception as e:self.reply({'error':str(e) or 'Invalid parameters'},400)
if __name__=='__main__':
    print('ME696 simulator: http://127.0.0.1:8765',flush=True);ThreadingHTTPServer(('127.0.0.1',8765),Handler).serve_forever()
