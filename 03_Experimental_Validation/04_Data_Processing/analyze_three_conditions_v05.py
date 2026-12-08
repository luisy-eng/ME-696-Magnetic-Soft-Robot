#!/usr/bin/env python3
"""ME696 manual assisted matched-duration displacement screen.
No automatic COM or actual magnet angular phase measured.
"""
import argparse, csv, json, math, os
from pathlib import Path
import cv2
import numpy as np

CONDITIONS = [
  ('Condition_01','C01_SPIN1625_6RPM_Trial01.MOV',1625,50/5),
  ('Condition_02','C02_SPIN1650_8p57RPM_Trial01.MOV',1650,35/5),
  ('Condition_03','C03_SPIN1700_14p74RPM_Trial01.MOV',1700,20.35/5),
]


def frame_at(cap, sec, fps):
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(round(sec * fps)))
    ok, image = cap.read()
    if not ok:
        raise RuntimeError(f'Could not read time {sec:.3f} seconds')
    return image


def pick(frame, title, zoom=4):
    """Two-stage full-view and magnified click returns full-frame coordinates."""
    h,w = frame.shape[:2]
    scale = min(1.0, 960.0/max(h,w))
    full = cv2.resize(frame, (round(w*scale),round(h*scale)))
    pending = []
    def cb(event,x,y,flags,arg):
        if event == cv2.EVENT_LBUTTONDOWN:
            pending[:] = [x,y]
    cv2.namedWindow('ME696 full frame',cv2.WINDOW_NORMAL)
    cv2.setMouseCallback('ME696 full frame',cb)
    print('  Click near:', title, '(ESC skips)',flush=True)
    while True:
        show = full.copy()
        cv2.putText(show, title[:85], (8,28), cv2.FONT_HERSHEY_SIMPLEX,0.55,(0,0,255),2)
        if pending:
            cv2.circle(show,tuple(pending),9,(0,0,255),2)
        cv2.imshow('ME696 full frame',show)
        key = cv2.waitKey(30) & 255
        if key == 27:
            cv2.destroyWindow('ME696 full frame')
            return None
        if pending:
            break
    cx,cy = pending[0]/scale,pending[1]/scale
    cv2.destroyWindow('ME696 full frame')
    rad = 120
    x0=max(0,int(cx)-rad);y0=max(0,int(cy)-rad)
    x1=min(w,int(cx)+rad);y1=min(h,int(cy)+rad)
    crop=frame[y0:y1,x0:x1]
    if crop.size==0:return None
    pic=cv2.resize(crop,(crop.shape[1]*zoom,crop.shape[0]*zoom),interpolation=cv2.INTER_LINEAR)
    chosen=[]
    def cb2(event,x,y,flags,arg):
        if event==cv2.EVENT_LBUTTONDOWN:chosen[:]=[x,y]
    cv2.namedWindow('ME696 zoomed confirm',cv2.WINDOW_NORMAL)
    cv2.setMouseCallback('ME696 zoomed confirm',cb2)
    while True:
        show=pic.copy()
        cv2.putText(show,'Click precise point, Enter confirms, ESC skips',(10,24),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,0,255),2)
        if chosen:cv2.circle(show,tuple(chosen),10,(0,0,255),2)
        cv2.imshow('ME696 zoomed confirm',show)
        key=cv2.waitKey(30)&255
        if key==27:
            cv2.destroyWindow('ME696 zoomed confirm')
            return None
        if chosen and key in (13,10,32):
            cv2.destroyWindow('ME696 zoomed confirm')
            return [round(x0+chosen[0]/zoom,3),round(y0+chosen[1]/zoom,3)]


def annotate(frame, marks, out):
    canvas=frame.copy()
    for label,pt in marks.items():
        if pt is None:continue
        p=tuple(int(round(x)) for x in pt)
        cv2.circle(canvas,p,16,(0,0,255),3)
        cv2.putText(canvas,label,(min(canvas.shape[1]-200,p[0]+20),max(30,p[1]-10)),cv2.FONT_HERSHEY_SIMPLEX,1,(0,0,255),3)
    cv2.imwrite(str(out),canvas)


def run_one(root,out,cond,filename,spin,period,start,diameter):
    path=root/cond/filename
    cap=cv2.VideoCapture(str(path))
    if not cap.isOpened():
        print(f'NOT FOUND / UNREADABLE: {path}')
        return {'condition':cond,'spin_us':spin,'status':'video_unreadable'}
    fps=cap.get(cv2.CAP_PROP_FPS);count=cap.get(cv2.CAP_PROP_FRAME_COUNT)
    dur=count/fps
    end=start+period
    if end>=dur:
        cap.release()
        print(f'{cond}: start={start}s + period={period:.3f}s exceeds duration={dur:.3f}s')
        return {'condition':cond,'spin_us':spin,'status':'window_exceeds_video','video_duration_s':dur}
    f0=frame_at(cap,start,fps);f1=frame_at(cap,end,fps)
    cap.release()
    print(f'\n=== {cond}, SPIN {spin} ===',flush=True)
    print(f'Video duration {dur:.3f}s | nominal single-revolution interval {start:.3f}-{end:.3f}s',flush=True)
    print('Choose the OUTER TOP RIM longest apparent diameter endpoints in START frame.',flush=True)
    rim_a=pick(f0,f'{cond} OUTER RIM endpoint A')
    rim_b=pick(f0,f'{cond} OUTER RIM endpoint B')
    strip_a=pick(f0,f'{cond} STRIP visible center at {start:.2f}s')
    strip_b=pick(f1,f'{cond} SAME STRIP feature at {end:.2f}s')
    print('Optional: stationary reference ON THE SAME PLANE as the strip. ESC to skip.',flush=True)
    ref_a=pick(f0,f'{cond} reference at {start:.2f}s ESC skip')
    ref_b=pick(f1,f'{cond} SAME reference at {end:.2f}s ESC skip') if ref_a is not None else None
    annotate(f0,{'rim A':rim_a,'rim B':rim_b,'strip start':strip_a,'ref start':ref_a},out/f'{cond}_start_annotated.jpg')
    annotate(f1,{'strip end':strip_b,'ref end':ref_b},out/f'{cond}_end_annotated.jpg')
    result={'condition':cond,'spin_us':spin,'voltage_v':5,'rpm_calibrated':60/period,
          'nominal_rev_period_s':period,'start_s':start,'end_s':end,
          'video_duration_s':round(dur,5),'rim_diameter_mm':diameter,
          'rim_a_px':rim_a,'rim_b_px':rim_b,'strip_start_px':strip_a,
          'strip_end_px':strip_b,'reference_start_px':ref_a,'reference_end_px':ref_b,
          'camera_correction':'none','phase_verified':False,
          'model_com_dx_mm':4.172158692140321,
          'measurement_type':'manual projected visible feature displacement, not verified COM',
          'status':'incomplete'}
    if not all(v is not None for v in [rim_a,rim_b,strip_a,strip_b]):
        return result
    rim=np.array(rim_b)-np.array(rim_a)
    rim_len=np.linalg.norm(rim)
    if rim_len<25:
        result['status']='invalid_rim';return result
    mm_px=diameter/rim_len
    d=np.array(strip_b)-np.array(strip_a)
    if ref_a is not None and ref_b is not None:
        # Reject reference on different plane: can bias more than no correction.
        d -= np.array(ref_b)-np.array(ref_a)
        result['camera_correction']='one-point translation (coplanarity user-supplied)'
    result.update(status='preliminary_uncertified',diameter_px=round(float(rim_len),4),
        mm_per_px_approx=round(float(mm_px),8),
        delta_image_x_px=round(float(d[0]),3),delta_image_y_px=round(float(d[1]),3),
        delta_image_x_mm_approx=round(float(d[0]*mm_px),5),
        delta_image_y_mm_approx=round(float(d[1]*mm_px),5),
        displacement_magnitude_mm_approx=round(float(np.linalg.norm(d)*mm_px),5))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data-dir',required=True,type=Path)
    p.add_argument('--out',required=True,type=Path)
    p.add_argument('--dish-mm',type=float,default=59.66)
    p.add_argument('--starts',type=float,nargs=3,metavar=('C01','C02','C03'),default=[1.0,1.0,1.0],help='Start times in seconds; select after spin has reached steady speed')
    p.add_argument('--only',choices=['1','2','3'],help='Run just one condition')
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    data=[]
    for i,(cond,name,spin,period) in enumerate(CONDITIONS):
        if args.only and str(i+1)!=args.only:continue
        record=run_one(args.data_dir,args.out,cond,name,spin,period,args.starts[i],args.dish_mm)
        data.append(record)
        file=args.out/f'{cond}_measurements.json'
        file.write_text(json.dumps(record,indent=2)+'\n')
        print('SAVED:',file)
        print('STATUS:',record['status'],'displacement:',record.get('displacement_magnitude_mm_approx','—'))
    if not args.only:
        with (args.out/'three_condition_screen.csv').open('w',newline='') as f:
            fields=['condition','spin_us','rpm_calibrated','nominal_rev_period_s','start_s','end_s','status','mm_per_px_approx','camera_correction','delta_image_x_mm_approx','delta_image_y_mm_approx','displacement_magnitude_mm_approx','model_com_dx_mm','phase_verified']
            writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(data)
        print('SAVED:',args.out/'three_condition_screen.csv')
    print('IMPORTANT: these are UNCERTIFIED image feature displacements. They are NOT COM X, actual phase is unknown; do NOT calculate model percentage error from magnitudes.')

if __name__=='__main__':main()
