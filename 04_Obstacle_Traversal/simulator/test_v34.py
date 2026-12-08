#!/usr/bin/env python3
"""Bounded server tests; --real executes the actual physical solvers."""
import json,sys,time,tempfile,threading,urllib.request,urllib.error,unittest
from pathlib import Path
from unittest.mock import patch
import server as s
class Public(s.Handler): calculation_mode='public'
class Test(unittest.TestCase):
    def setUp(self):
        with s.lock:s.jobs.clear();s.last_public_start=float('-inf')
        self.http=s.ThreadingHTTPServer(('127.0.0.1',0),Public)
        self.thread=threading.Thread(target=self.http.serve_forever,daemon=True);self.thread.start()
        self.base='http://127.0.0.1:'+str(self.http.server_port)
    def tearDown(self):self.http.shutdown();self.http.server_close();self.thread.join()
    def req(self,path,data=None):
        body=None if data is None else json.dumps(data).encode()
        try:
            with urllib.request.urlopen(urllib.request.Request(self.base+path,data=body,headers={'Content-Type':'application/json'}),timeout=10) as r:return r.status,json.loads(r.read())
        except urllib.error.HTTPError as e:return e.code,json.loads(e.read())
    def wait(self,id,limit=660):
        end=time.monotonic()+limit
        while time.monotonic()<end:
            code,j=self.req('/api/status/'+id);self.assertEqual(code,200)
            if j['state']!='running':return j
            time.sleep(.3 if not REAL else 1)
        self.fail('job polling timeout')
    def test_validation_and_default(self):
        code,d=self.req('/api/refs');self.assertEqual(code,200);self.assertEqual(d['mode'],'public');self.assertEqual(d['run_defaults']['duration'],.1)
        code,d=self.req('/api/deform-default');self.assertEqual(code,200);self.assertTrue(d['equilibrium_screen_pass']);self.assertEqual(len(d['nodes_mm']),13)
        for params in [{'segments':24,'dt':1e-6},{'duration':.2},{'field_mt':float('nan')},{'field_mt':True},{'extra':5},{'dt':0}]:self.assertEqual(self.req('/api/run',params)[0],400)
        self.assertEqual(self.req('/api/deform',{'gap_mm':0})[0],400)
        self.assertEqual(self.req('/api/result/../secret')[0],404)
    def test_mock_job_timeout_and_cleanup(self):
        refs_before={r: (s.RESULTS/r/'v25_summary.json').read_bytes() for r in s.available()}
        started=threading.Event();release=threading.Event();paths=[]
        def timeout(cmd,**kwargs):
            paths.append(Path(cmd[cmd.index('--out')+1]).parent.parent);started.set();release.wait(2);raise s.subprocess.TimeoutExpired(cmd,kwargs['timeout'])
        with patch.object(s.subprocess,'run',side_effect=timeout):
            code,j=self.req('/api/deform',{});self.assertEqual(code,202);self.assertTrue(started.wait(2))
            self.assertEqual(self.req('/api/run',{})[0],409);release.set()
            result=self.wait(j['id']);self.assertEqual(result['state'],'failed');self.assertIn('time limit',result['last']);self.assertFalse(paths[0].exists())
            self.assertEqual(self.req('/api/deform',{})[0],429)
        for r,b in refs_before.items():self.assertEqual((s.RESULTS/r/'v25_summary.json').read_bytes(),b)
        with s.lock:s.jobs[j['id']]['finished']=time.monotonic()-s.RESULT_TTL-1;s.prune_jobs()
        self.assertEqual(self.req('/api/status/'+j['id'])[0],404)
    @unittest.skipUnless('--real' in sys.argv,'run --real to exercise actual solver')
    def test_real_calculations(self):
        code,j=self.req('/api/deform',{'angle_deg':180.});self.assertEqual(code,202);self.assertEqual(self.wait(j['id'],120)['state'],'done')
        code,d=self.req('/api/result/'+j['id']);self.assertEqual(code,200);self.assertEqual(d['params']['angle_deg'],180.);self.assertEqual(len(d['nodes_mm']),13)
        _,base=self.req('/api/deform-default');self.assertNotEqual(base['nodes_mm'],d['nodes_mm'])
        with s.lock:s.last_public_start=float('-inf')
        code,j=self.req('/api/run',{'duration':.02,'field_mt':15.});self.assertEqual(code,202);self.assertEqual(self.wait(j['id'],660)['state'],'done')
        code,d=self.req('/api/result/'+j['id']);self.assertEqual(code,200);self.assertEqual(d['summary']['field_mt'],15.);self.assertAlmostEqual(d['summary']['duration_s'],.02);self.assertGreater(len(d['poses']),10)
REAL='--real' in sys.argv
if __name__=='__main__':unittest.main(argv=[x for x in sys.argv if x!='--real'],verbosity=2)
