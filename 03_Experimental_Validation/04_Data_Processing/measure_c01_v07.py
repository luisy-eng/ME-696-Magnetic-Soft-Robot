#!/usr/bin/env python3
"""Targeted Condition 01 measurement. No camera registration or COM claim.

Uses 59.66 mm outside dish diameter / calibrated major ellipse axis 1418.5758 px
from v02 at t=2 s. Two manual strip selections at 1.5 and 11.5 s.
Outputs saved separately; does not overwrite prior measurements.
"""
import argparse, csv, json, math
from pathlib import Path
import cv2


def frame_at(capture, fps, time_s):
    capture.set(cv2.CAP_PROP_POS_FRAMES, round(time_s*fps))
    ok, frame = capture.read()
    if not ok:
        raise RuntimeError(f'Cannot read frame at {time_s:.2f} seconds')
    return frame


def click_zoom(frame, title, guess_xy, crop_side=720):
    h,w=frame.shape[:2]
    gx,gy=guess_xy
    x0=max(0,min(w-crop_side,int(gx-crop_side/2)))
    y0=max(0,min(h-crop_side,int(gy-crop_side/2)))
    x1=min(w,x0+crop_side); y1=min(h,y0+crop_side)
    crop=frame[y0:y1,x0:x1].copy()
    scale=1.25
    shown=cv2.resize(crop,None,fx=scale,fy=scale)
    win='ME696 C01 v07 — click dark strip; ENTER accept; ESC skip'
    point=[None]
    cv2.namedWindow(win,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win,shown.shape[1],shown.shape[0])
    def on_mouse(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN:
            point[0]=(x,y)
    cv2.setMouseCallback(win,on_mouse)
    print(f'{title}: find the dark strip in the cropped frame. Click once then ENTER; R resets; ESC skips.', flush=True)
    while True:
        img=shown.copy()
        cv2.rectangle(img,(0,0),(img.shape[1],72),(32,32,32),-1)
        cv2.putText(img,title,(12,28),cv2.FONT_HERSHEY_SIMPLEX,.7,(255,255,255),2)
        cv2.putText(img,'Click once + ENTER | R reset | ESC skip',(12,55),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),1)
        if point[0]:
            cv2.circle(img,point[0],12,(0,0,255),3)
        cv2.imshow(win,img)
        key=cv2.waitKey(40)&0xFF
        if key in (10,13,32) and point[0] is not None:
            x,y=point[0]
            xy=[round(x0+x/scale,3),round(y0+y/scale,3)]
            cv2.destroyWindow(win)
            return xy
        if key in (ord('r'),ord('R')): point[0]=None
        if key==27:
            cv2.destroyWindow(win)
            return None


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--video',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--start-s',type=float,default=1.5)
    p.add_argument('--end-s',type=float,default=11.5)
    p.add_argument('--dish-mm',type=float,default=59.66)
    p.add_argument('--calibrated-major-px',type=float,default=1418.5758056640625)
    args=p.parse_args()
    if not args.video.is_file(): raise SystemExit('Missing video: '+str(args.video))
    cap=cv2.VideoCapture(str(args.video))
    if not cap.isOpened(): raise SystemExit('OpenCV cannot open '+str(args.video))
    fps=cap.get(cv2.CAP_PROP_FPS)
    length=cap.get(cv2.CAP_PROP_FRAME_COUNT)/fps
    if args.start_s<0 or args.end_s<=args.start_s or args.end_s>=length:
        raise SystemExit(f'Invalid interval (video length {length:.2f}s)')
    start=frame_at(cap,fps,args.start_s)
    end=frame_at(cap,fps,args.end_s)
    cap.release()
    # Earlier C01 manually reviewed coordinates at 1.5 and 11.0 s guide the crops only.
    a=click_zoom(start,f'C01 STRIP at {args.start_s:.2f}s', (682,2005))
    b=click_zoom(end,f'C01 STRIP at {args.end_s:.2f}s', (1119,2140))
    args.out.mkdir(parents=True,exist_ok=True)
    data=dict(condition='Condition_01',spin_us=1625,voltage_v=5,nominal_rpm=6.,
              start_s=args.start_s,end_s=args.end_s,strip_start_px=a,strip_end_px=b,
              rim_diameter_mm=args.dish_mm,calibrated_major_px=args.calibrated_major_px,
              calibration='C01 v02 dish ellipse at 2s; single major-axis length scale; assumes unchanged camera scale',
              camera_registration=False,phase_verified=False,
              result_status='incomplete' if a is None or b is None else 'preliminary_uncertified',
              warning='Projected tracked feature, not COM X. Camera moves; scale is from different frame; nominal rotor period not phase verified.')
    if a is not None and b is not None:
        dx=b[0]-a[0];dy=b[1]-a[1]
        s=args.dish_mm/args.calibrated_major_px
        data.update(dx_px=round(dx,3),dy_px=round(dy,3),approx_mm_per_px=round(s,8),
                    approx_dx_mm=round(dx*s,5),approx_dy_mm=round(dy*s,5),
                    approx_magnitude_mm=round(math.hypot(dx,dy)*s,5))
    (args.out/'C01_targeted_v07.json').write_text(json.dumps(data,indent=2)+'\n')
    with (args.out/'C01_targeted_v07.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data));w.writeheader();w.writerow(data)
    print(json.dumps(data,indent=2));print('SAVED:',args.out/'C01_targeted_v07.json')
    print('NOT CERTIFIED: camera motion and model-alignment remain unresolved.')

if __name__=='__main__':main()
