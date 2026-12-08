#!/usr/bin/env python3
"""ME696 v3.4: bounded public predictions and full local research runs.
Public results are temporary; reference trajectories are never overwritten.
"""
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlsplit
from contextlib import nullcontext
import json, subprocess, sys, threading, uuid, os, math, time, tempfile

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
RESULTS=ROOT/'results'
FIGURES=ROOT/'figures'
REFS=['v25_final_settling','v25_gap18','v25_final_dt2','v25_final_N24','v25_traversal','v25_narrow']
DEFAULT={'field_mt':16.5,'phase_deg':45,'switch_deg':162,'profile':'harmonic','gap_mm':1.8,'height_mm':1.85,'width_mm':1.,'field_off_ms':37,'duration':.2,'segments':12,'dt':4e-6,'mu':.35}
LIMITS={'field_mt':(5,30),'phase_deg':(-180,180),'switch_deg':(0,180),'gap_mm':(.1,5),'height_mm':(1.85,5),'width_mm':(.2,3),'field_off_ms':(0,200),'duration':(.02,.25),'mu':(0,1)}
DEFORM_DEFAULT={'angle_deg':90.,'gap_mm':41.02,'offset_mm':0.,'phase_deg':45.,'profile':'harmonic','stiffness_kpa':84.5}
DEFORM_LIMITS={'angle_deg':(-180,360),'gap_mm':(30,60),'offset_mm':(-12.7,12.7),'phase_deg':(-180,180),'stiffness_kpa':(60,110)}
PUBLIC_DEFAULT=dict(DEFAULT,duration=.1)
PUBLIC_MAX_DURATION=.1
PUBLIC_TIMEOUT=600
DEFORM_TIMEOUT=90
LOCAL_TIMEOUT=1800
MAX_BODY=8192
MAX_RESULT=2*1024*1024
MAX_COMPLETED=4
RESULT_TTL=1800
PUBLIC_COOLDOWN=5
jobs={}
lock=threading.RLock()
last_public_start=float('-inf')


def number(value,name):
    if isinstance(value,bool) or not isinstance(value,(int,float)):
        raise ValueError(f'{name}: a number is required')
    value=float(value)
    if not math.isfinite(value): raise ValueError(f'{name}: value must be finite')
    return value


def clean_params(data,defaults,limits):
    if not isinstance(data,dict): raise ValueError('Expected a JSON object')
    if set(data)-set(defaults): raise ValueError('Unknown input field(s)')
    a=dict(defaults);a.update(data)
    for k,(lo,hi) in limits.items():
        a[k]=number(a[k],k)
        if not lo<=a[k]<=hi: raise ValueError(f'{k}: allowed range {lo}–{hi}')
    if a['profile'] not in ('harmonic','uniform'): raise ValueError('Choose harmonic or uniform magnetization')
    return a


def validate(data,mode='local'):
    a=clean_params(data,PUBLIC_DEFAULT if mode=='public' else DEFAULT,LIMITS)
    a['segments']=number(a['segments'],'segments')
    a['dt']=number(a['dt'],'dt')
    if a['segments'] not in (12,24): raise ValueError('Choose 12 or 24 segments')
    a['segments']=int(a['segments'])
    if a['dt'] not in (4e-6,2e-6,1e-6) or (a['segments']==24 and a['dt']!=1e-6):
        raise ValueError('Unsupported mesh/time-step combination')
    if mode=='public' and (a['duration']>PUBLIC_MAX_DURATION or a['segments']!=12 or a['dt']!=4e-6):
        raise ValueError('Public runs: 12 segments, 4 µs time step, 0.02–0.10 s duration. Use the public defaults or run locally for finer/longer calculations.')
    return a


def validate_deformation(data): return clean_params(data,DEFORM_DEFAULT,DEFORM_LIMITS)


def available():
    return [r for r in REFS if (RESULTS/r/'v25_trajectory.json').is_file() and (RESULTS/r/'v25_summary.json').is_file()]


def prune_jobs():
    """Call with lock held. Keep active jobs and a small, temporary result cache."""
    now=time.monotonic()
    completed=sorted(((j.get('finished',now),k) for k,j in jobs.items() if j['state']!='running'),reverse=True)
    for i,(finished,k) in enumerate(completed):
        if i>=MAX_COMPLETED or now-finished>RESULT_TTL: jobs.pop(k,None)


def tail_log(path):
    if not path: return ''
    try:
        with Path(path).open('rb') as f:
            f.seek(0,2); f.seek(max(0,f.tell()-4096)); lines=f.read().decode('utf-8','replace').splitlines()
        return next((s[:450] for s in reversed(lines) if '%' in s or 'INITIAL' in s or 'seed' in s),'')
    except OSError: return ''


def worker(job_id,a,kind='dynamic',mode='local'):
    result=None; state='failed'; message='Calculation did not complete.'
    # A public job never writes inside the tracked results tree.
    try:
        context=tempfile.TemporaryDirectory(prefix='me696-v34-') if mode=='public' else nullcontext(None)
        with context as temp:
            out=Path(temp)/'result' if temp else RESULTS/job_id
            fig=Path(temp)/'figures' if temp else FIGURES/job_id
            out.mkdir(parents=True,exist_ok=True)
            log=out/'run.log'
            if kind=='deformation':
                cmd=[sys.executable,'-u',str(HERE/'solver_deformation_v34.py'),'--out',str(out/'deformation.json')]
                timeout=DEFORM_TIMEOUT
            else:
                cmd=[sys.executable,'-u',str(HERE/'solver_v30.py'),'--out',str(out),'--figures',str(fig)]
                timeout=PUBLIC_TIMEOUT if mode=='public' else LOCAL_TIMEOUT
            for k,v in a.items(): cmd.extend(['--'+k.replace('_','-'),str(v)])
            env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',NUMEXPR_NUM_THREADS='1',MPLBACKEND='Agg')
            if temp: env['MPLCONFIGDIR']=str(Path(temp)/'mpl')
            with lock: jobs[job_id]['log']=str(log)
            with log.open('w') as f:
                # subprocess.run kills and waits for the child on timeout.
                p=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,env=env,timeout=timeout,check=False)
            if p.returncode!=0:
                # Do not expose server paths, stack traces or internal logs publicly.
                message='Solver could not produce a finite result for these inputs. Try the default inputs or use the local solver for diagnostics.'
                if mode=='local': message+=' See '+str(log)
            else:
                files=[out/'deformation.json'] if kind=='deformation' else [out/'v25_summary.json',out/'v25_trajectory.json']
                if sum(f.stat().st_size for f in files)>MAX_RESULT: raise ValueError('Output exceeds result limit')
                if kind=='deformation': result=dict(json.loads(files[0].read_text()),id=job_id)
                else: result={'id':job_id,'summary':json.loads(files[0].read_text()),'poses':json.loads(files[1].read_text())}
                if len(json.dumps(result,allow_nan=False).encode())>MAX_RESULT: raise ValueError('Output exceeds result limit')
                state='done'; message='Calculation complete. Export the result to keep a copy.' if mode=='public' else 'Calculation complete. Local output saved in results/'+job_id
    except subprocess.TimeoutExpired:
        message='Calculation reached the server time limit. Try a shorter run or use the local solver.'
    except Exception:
        message='Calculation failed or returned invalid output. Try the default inputs; use local execution for detailed diagnostics.'
    finally:
        with lock:
            if job_id in jobs:
                jobs[job_id].update(state=state,last=message,finished=time.monotonic(),result=result if state=='done' else None,log=None)
                prune_jobs()


class Handler(BaseHTTPRequestHandler):
    calculation_mode='local'  # direct local simulator server
    def setup(self):
        super().setup(); self.connection.settimeout(15)
    def mode(self):
        # Never allow unrestricted local settings when bound to a non-loopback host.
        mode=self.calculation_mode
        if mode=='local' and self.server.server_address[0] not in ('127.0.0.1','::1','localhost'): return 'public'
        return mode
    def reply(self,obj,status=200):
        b=json.dumps(obj,allow_nan=False).encode()
        self.send_response(status);self.send_header('Content-Type','application/json; charset=utf-8');self.send_header('Content-Length',str(len(b)));self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(b)
    def static(self,path):
        b=path.read_bytes();self.send_response(200);self.send_header('Content-Type','text/html; charset=utf-8');self.send_header('Content-Length',str(len(b)));self.end_headers();self.wfile.write(b)
    def do_GET(self):
        path=urlsplit(self.path).path
        try:
            if path=='/': return self.static(HERE/'index.html')
            if path in ('/deformation','/deformation/'): return self.static(HERE/'deformation.html')
            if path=='/api/refs':
                mode=self.mode()
                return self.reply({'refs':available(),'defaults':DEFAULT,'run_defaults':PUBLIC_DEFAULT if mode=='public' else DEFAULT,'mode':mode,'deform_defaults':DEFORM_DEFAULT,'public_max_duration_s':PUBLIC_MAX_DURATION,'public_timeout_s':PUBLIC_TIMEOUT,'deform_timeout_s':DEFORM_TIMEOUT})
            if path=='/api/deform-default': return self.reply(dict(json.loads((HERE/'deformation_default.json').read_text()),id='nominal_deformation_default'))
            if path.startswith('/api/status/'):
                job_id=path.rsplit('/',1)[-1]
                with lock:
                    prune_jobs(); job=jobs.get(job_id)
                    if not job: return self.reply({'error':'Job not found or expired'},404)
                    info={k:job[k] for k in ('state','last','kind','params')}; log=job.get('log')
                if info['state']=='running': info['last']=tail_log(log) or info['last']
                return self.reply(info)
            if path.startswith('/api/result/'):
                r=path.rsplit('/',1)[-1]
                if r in available():
                    d=RESULTS/r
                    return self.reply({'id':r,'summary':json.loads((d/'v25_summary.json').read_text()),'poses':json.loads((d/'v25_trajectory.json').read_text())})
                with lock:
                    prune_jobs(); j=jobs.get(r); result=j.get('result') if j and j['state']=='done' else None
                if result is None: return self.reply({'error':'Result unavailable or expired'},404)
                return self.reply(result)
            return self.reply({'error':'Not found'},404)
        except (OSError,ValueError,KeyError): return self.reply({'error':'Requested data could not be read'},400)
    def do_POST(self):
        global last_public_start
        path=urlsplit(self.path).path
        if path not in ('/api/run','/api/deform'): return self.reply({'error':'Not found'},404)
        mode=self.mode()
        if mode=='off': return self.reply({'error':'New calculations are temporarily disabled. Saved results remain available.'},403)
        try:
            n=int(self.headers.get('Content-Length','0'))
            if not 0<n<=MAX_BODY or self.headers.get_content_type()!='application/json' or self.headers.get('Transfer-Encoding'):
                return self.reply({'error':'Expected a JSON request no larger than 8 KiB'},400)
            raw=self.rfile.read(n)
            if len(raw)!=n: raise ValueError('Incomplete request')
            data=json.loads(raw)
            kind='deformation' if path=='/api/deform' else 'dynamic'
            a=validate_deformation(data) if kind=='deformation' else validate(data,mode)
        except (ValueError,TypeError,UnicodeError,TimeoutError) as e:
            return self.reply({'error':str(e)[:250] or 'Invalid parameters'},400)
        with lock:
            prune_jobs()
            if any(j['state']=='running' for j in jobs.values()): return self.reply({'error':'A calculation is already running on this shared server. Try again when it finishes.'},409)
            now=time.monotonic()
            if mode=='public' and now-last_public_start<PUBLIC_COOLDOWN:
                return self.reply({'error':'Please allow five seconds between public calculation starts.'},429)
            job_id=('v34_def_' if kind=='deformation' else 'v30_')+uuid.uuid4().hex[:12]
            jobs[job_id]={'state':'running','last':'Initializing equilibrium…','kind':kind,'params':a,'log':None,'result':None}
            if mode=='public': last_public_start=now
            threading.Thread(target=worker,args=(job_id,a,kind,mode),daemon=True).start()
        return self.reply({'id':job_id,'kind':kind},202)

if __name__=='__main__':
    print('ME696 simulator: http://127.0.0.1:8765',flush=True)
    ThreadingHTTPServer(('127.0.0.1',8765),Handler).serve_forever()
