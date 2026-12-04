from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess, time
ROOT=Path(__file__).resolve().parent
src=ROOT/'cad/me696_xy_scotch_yoke_v03.scad';out=ROOT/'stl';out.mkdir(exist_ok=True)
parts=['x_base','x_carriage','y_carriage','x_runner','y_runner','x_rail_cap','y_rail_cap','servo_cassette','crank_disk','pin_roller','shim2','shim4','foot']
def run(name):
 t=time.time();cmd=['openscad','-o',str(out/f'{name}.stl'),'-D',f'part="{name}"',str(src)];r=subprocess.run(cmd,capture_output=True,text=True,timeout=150);return name,r.returncode,int(time.time()-t),r.stderr[-300:]
with ThreadPoolExecutor(max_workers=3) as executor:
 futs=[executor.submit(run,name) for name in parts]
 for fut in as_completed(futs): print(*fut.result(),flush=True)
