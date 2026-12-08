#!/usr/bin/env python3
"""ME696 v0.6 minimal correction of v0.5 manual measurements, no overwrite.
One click + Enter per point; rim diameter is just approximate; no model error computed.
"""
import argparse, csv, json, math
from pathlib import Path
import cv2
import numpy as np

CONDS=[('Condition_01', 'C01_SPIN1625_6RPM_Trial01.MOV',1625,10.0),('Condition_02','C02_SPIN1650_8p57RPM_Trial01.MOV',1650,7.0),('Condition_03','C03_SPIN1700_14p74RPM_Trial01.MOV',1700,4.07)]
FIELDS=[('rim_a_px','start','Outside LEFT rim point'),('rim_b_px','start','Outside RIGHT rim point'),('strip_start_px','start','DARK STRIP center at start'),('strip_end_px','end','DARK STRIP center at end')]

def load_frame(cap, seconds,fps):
    cap.set(cv2.CAP_PROP_POS_FRAMES,round(seconds*fps))
    ok,fr=cap.read()
    if not ok: raise RuntimeError(f'No frame at {seconds}s')
    return fr

def select(frame, prompt, old=None):
    h,w=frame.shape[:2]
    scale=min(1.,1050/max(h,w))
    resized=cv2.resize(frame,(round(w*scale),round(h*scale)))
    selected=[None if old is None else (float(old[0])*scale,float(old[1])*scale)]
    win='ME696 v06 - one click, ENTER confirms, R resets, ESC skips'
    cv2.namedWindow(win,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win,resized.shape[1],resized.shape[0])
    def click(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN: selected[0]=(x,y)
    cv2.setMouseCallback(win,click)
    print(f'    {prompt}: click ONCE, then ENTER; R to clear, ESC to skip',flush=True)
    while True:
        show=resized.copy()
        cv2.rectangle(show,(0,0),(show.shape[1],74),(35,35,35),-1)
        cv2.putText(show,prompt[:76],(8,25),cv2.FONT_HERSHEY_SIMPLEX,.58,(255,255,255),2)
        cv2.putText(show,'ONE click -> ENTER  |  R reset  |  ESC skip',(8,55),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1)
        if selected[0] is not None:
            pos=tuple(int(round(q)) for q in selected[0]); cv2.circle(show,pos,9,(0,0,255),2)
        cv2.imshow(win,show)
        key=cv2.waitKey(40)&255
        if key in (13,10,32) and selected[0] is not None:
            xy=[round(float(q/scale),3) for q in selected[0]];cv2.destroyWindow(win);return xy
        if key in (ord('r'),ord('R')):selected[0]=None
        if key==27:cv2.destroyWindow(win);return None

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--data-dir',type=Path,required=True)
    p.add_argument('--previous',type=Path,required=True,help='v05_Corrected directory containing JSONs')
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--only',choices=['1','2','3','all'],default='all')
    p.add_argument('--dish-mm',type=float,default=59.66)
    args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    results=[]
    for i,(condition,filename,spin,period) in enumerate(CONDS,1):
        if args.only not in ('all',str(i)):continue
        prior=args.previous/f'{condition}_measurements.json'
        if not prior.exists():raise SystemExit('Missing prior result: '+str(prior))
        rec=json.loads(prior.read_text());video=args.data_dir/condition/filename
        cap=cv2.VideoCapture(str(video))
        if not cap.isOpened():raise SystemExit('Cannot read video: '+str(video))
        fps=cap.get(cv2.CAP_PROP_FPS)
        st=float(rec['start_s']);en=float(rec['end_s'])
        start=load_frame(cap,st,fps);end=load_frame(cap,en,fps);cap.release()
        print(f'\n=== {condition}: review 4 points at {st:.2f}s and {en:.2f}s ===')
        for key,which,prompt in FIELDS:
            old=rec.get(key)
            # Existing bad rim pair: always reselect both. Allow verified existing feature points by Enter.
            use_old=old if key.startswith('strip') else None
            new=select(start if which=='start' else end,prompt,old=use_old)
            rec[key]=new
            print('   ',key,'=',new)
        rec['reference_start_px']=None;rec['reference_end_px']=None
        rec['camera_correction']='none (no coplanar reference available)'
        rec['phase_verified']=False
        a,b,s,e=(rec.get(k) for k in ('rim_a_px','rim_b_px','strip_start_px','strip_end_px'))
        rec.pop('diameter_px',None);rec.pop('mm_per_px_approx',None)
        for k in ['delta_image_x_px','delta_image_y_px','delta_image_x_mm_approx','delta_image_y_mm_approx','displacement_magnitude_mm_approx']:rec.pop(k,None)
        if any(z is None for z in (a,b,s,e)):
            rec['status']='incomplete'
        else:
            diameter=float(np.linalg.norm(np.array(b)-np.array(a)))
            if diameter<300:
                rec['status']='invalid_rim';rec['diameter_px']=round(diameter,2)
            else:
                scale=args.dish_mm/diameter
                d=np.array(e)-np.array(s)
                rec.update(status='preliminary_uncertified',diameter_px=round(diameter,3),mm_per_px_approx=round(scale,8),
                    delta_image_x_px=round(float(d[0]),3),delta_image_y_px=round(float(d[1]),3),
                    delta_image_x_mm_approx=round(float(d[0]*scale),5),delta_image_y_mm_approx=round(float(d[1]*scale),5),
                    displacement_magnitude_mm_approx=round(float(np.linalg.norm(d)*scale),5))
                if diameter<600:rec['quality_warning']='Rim selection under 600px: check that endpoints truly span the outer diameter'
        rec['measurement_type']='approximate same-feature projected displacement; not COM, no camera registration or phase verification'
        (args.out/f'{condition}_measurements.json').write_text(json.dumps(rec,indent=2)+'\n')
        print('STATUS:',rec['status'],'approx displacement:',rec.get('displacement_magnitude_mm_approx','—'),'mm')
        results.append(rec)
    if len(results)>0:
        with (args.out/'v06_screen.csv').open('w',newline='') as f:
            cols=['condition','spin_us','rpm_calibrated','status','start_s','end_s','diameter_px','mm_per_px_approx','delta_image_x_mm_approx','delta_image_y_mm_approx','displacement_magnitude_mm_approx']
            wr=csv.DictWriter(f,fieldnames=cols,extrasaction='ignore');wr.writeheader();wr.writerows(results)
    print('These values are UNCERTIFIED projected feature displacements. Do not calculate model COM error.')

if __name__=='__main__':main()
