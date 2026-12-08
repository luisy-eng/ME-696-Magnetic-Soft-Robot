#!/usr/bin/env python3
"""ME696 Condition 01: reviewed dark-blob tracking with a stationary reference.

Creates a NEW v03 result directory. Never overwrites v01/v02 data.
Press left-click to replace suggested strip center; right-click to set fixed reference.
Keys: a accept frame (requires both), s skip, q finish and save.
"""
import argparse, csv, json
from pathlib import Path
import cv2
import numpy as np


def load_previous(path):
    if not path or not path.exists():
        return {}
    with path.open(newline='') as f:
        rows=list(csv.DictReader(f))
    result={}
    for row in rows:
        if row.get('x_px') and row.get('y_px'):
            result[round(float(row['time_s']),3)]=(float(row['x_px']),float(row['y_px']))
    return result


def propose_dark_blob(frame, anchor, radius=85):
    """Detect local dark component near initial manual selection (not guaranteed strip)."""
    if anchor is None: return None, 'no_seed'
    x0,y0=map(int,map(round,anchor))
    h,w=frame.shape[:2]; x1=max(0,x0-radius);y1=max(0,y0-radius)
    x2=min(w,x0+radius+1);y2=min(h,y0+radius+1)
    if x2-x1<16 or y2-y1<16: return None,'seed_out_of_bounds'
    roi=frame[y1:y2,x1:x2]
    gray=cv2.cvtColor(roi,cv2.COLOR_BGR2GRAY)
    blur=cv2.GaussianBlur(gray,(5,5),0)
    # Threshold below local bright background. Printed shapes and shadows may also qualify.
    value=max(28,min(145,int(np.percentile(blur,22))))
    binary=(blur<value).astype(np.uint8)*255
    cnts,_=cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    candidates=[]
    for c in cnts:
        area=cv2.contourArea(c)
        if not 6<=area<=1600: continue
        mm=cv2.moments(c)
        if mm['m00']<=0:continue
        x=x1+mm['m10']/mm['m00'];y=y1+mm['m01']/mm['m00']
        d=np.hypot(x-x0,y-y0)
        if d<=radius*0.8:candidates.append((d,-area,x,y))
    if not candidates:return None,'no_dark_component'
    candidates.sort()
    return (float(candidates[0][2]),float(candidates[0][3])),'suggestion_only'


def draw(frame, strip, ref, t, status, width=1200):
    s=min(1.0,width/frame.shape[1]); h,w=frame.shape[:2]
    out=cv2.resize(frame,(round(w*s),round(h*s)),interpolation=cv2.INTER_AREA)
    def mark(point,color,text):
        if point is None:return
        x,y=(round(point[0]*s),round(point[1]*s))
        cv2.drawMarker(out,(x,y),color,cv2.MARKER_CROSS,28,3)
        cv2.putText(out,text,(max(5,x+15),max(40,y-15)),cv2.FONT_HERSHEY_SIMPLEX,.8,color,2)
    mark(strip,(0,0,255),'STRIP')
    mark(ref,(0,255,0),'FIXED REFERENCE')
    cv2.rectangle(out,(0,0),(out.shape[1],95),(5,5,5),-1)
    cv2.putText(out,f'{t:.2f}s | {status}',(12,27),cv2.FONT_HERSHEY_SIMPLEX,.7,(255,255,255),2)
    cv2.putText(out,'LEFT: strip  RIGHT: static ref  A: accept  S: skip  Q: save+exit',
                (12,58),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),2)
    return out,s


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--video',type=Path,required=True)
    p.add_argument('--previous-track',type=Path,default=None)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--start',type=float,default=1.5)
    p.add_argument('--end',type=float,default=9.5)
    p.add_argument('--step',type=float,default=.5)
    p.add_argument('--view-width',type=int,default=1200)
    p.add_argument('--diameter-mm',type=float,default=59.66)
    args=p.parse_args()
    if args.step<=0 or args.start<0 or args.end<args.start:raise SystemExit('Invalid time range')
    args.out.mkdir(parents=True,exist_ok=True)
    if (args.out/'v03_reviewed_points.csv').exists():
        raise SystemExit('Output already exists. Choose a fresh --out folder to protect review data.')
    previous=load_previous(args.previous_track)
    cap=cv2.VideoCapture(str(args.video))
    if not cap.isOpened():raise SystemExit(f'Cannot open: {args.video}')
    fps=cap.get(cv2.CAP_PROP_FPS); nframes=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    if fps<=0:raise SystemExit('Invalid source FPS')
    duration=nframes/fps
    print(f'Source: {nframes} frames at {fps:.4f} fps ({duration:.3f}s)')
    print('IMPORTANT: camera moves. Use the SAME stationary feature on the ROBOT PLANE in each frame.')
    print('The fixed reference may be a card corner/mark on the strip support; NOT the moving magnet.')
    print('Suggested strip position is unverified until you review it.')
    rows=[]; lastref=None
    times=np.arange(args.start,min(args.end,duration-1/fps)+.00001,args.step)
    for t in times:
        t=round(float(t),3)
        index=min(nframes-1,round(t*fps))
        cap.set(cv2.CAP_PROP_POS_FRAMES,index)
        ok,frame=cap.read()
        if not ok:print('SKIP: decode',t);continue
        seed=previous.get(round(t,3))
        suggested,reason=propose_dark_blob(frame,seed)
        active={'strip':suggested or seed,'ref':lastref,'status':'unverified suggestion '+reason}
        window='ME696 Condition01 v03 review'
        cv2.namedWindow(window,cv2.WINDOW_NORMAL)
        def on_mouse(event,x,y,flags,param):
            s=active['scale']
            pos=(float(x/s),float(y/s))
            if event==cv2.EVENT_LBUTTONDOWN:
                active['strip']=pos;active['status']='manual strip selection'
            elif event==cv2.EVENT_RBUTTONDOWN:
                active['ref']=pos;active['status']='manual static reference selection'
        cv2.setMouseCallback(window,on_mouse)
        while True:
            preview,s=draw(frame,active['strip'],active['ref'],t,active['status'],args.view_width)
            active['scale']=s
            cv2.imshow(window,preview)
            k=cv2.waitKey(50)&255
            if k==ord('a'):
                if active['strip'] is None or active['ref'] is None:
                    print(f'{t:.2f}s: need BOTH strip and fixed reference; select with mouse')
                    continue
                x,y=active['strip'];rx,ry=active['ref']
                rows.append({'time_s':t,'frame':index,'strip_x_px':x,'strip_y_px':y,
                             'reference_x_px':rx,'reference_y_px':ry,
                             'relative_x_px':x-rx,'relative_y_px':y-ry,
                             'selection_status':active['status']})
                lastref=active['ref']
                print(f'{t:.2f}s: ACCEPT strip=({x:.1f},{y:.1f}) ref=({rx:.1f},{ry:.1f})')
                cv2.imwrite(str(args.out/f'v03_review_{t:.2f}s.jpg'),preview)
                break
            if k==ord('s'):
                print(f'{t:.2f}s: SKIPPED')
                break
            if k in (ord('q'),27):
                print('Review stopped early, saving accepted points.')
                cv2.destroyAllWindows()
                return save(args,rows,fps,duration)
        cv2.destroyAllWindows()
    cap.release()
    save(args,rows,fps,duration)


def save(args,rows,fps,duration):
    csvfile=args.out/'v03_reviewed_points.csv'
    fields=['time_s','frame','strip_x_px','strip_y_px','reference_x_px','reference_y_px',
            'relative_x_px','relative_y_px','selection_status']
    with csvfile.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
    summary={'method':'user-reviewed dark feature plus static reference, translation-only registration',
             'n_accepted':len(rows),'source_fps':fps,'source_duration_s':duration,
             'dish_outer_diameter_mm':args.diameter_mm,
             'warning':'NO physical millimeter displacement certified. Camera may rotate/zoom, '
                       'reference may not be coplanar, actual magnet phase is unknown.'}
    if len(rows)>=2:
        a,b=rows[0],rows[-1]
        drx=b['relative_x_px']-a['relative_x_px'];dry=b['relative_y_px']-a['relative_y_px']
        summary['reference_corrected_pixel_displacement']={'dx_px':drx,'dy_px':dry,
                    'magnitude_px':float(np.hypot(drx,dry)),'start_s':a['time_s'],'end_s':b['time_s']}
        # A deliberately separate rough-scale number, not definitive measurement:
        major_px=1418.5758056640625
        rough=args.diameter_mm/major_px
        summary['rough_major_axis_mm_per_px']=rough
        summary['rough_magnitude_mm_UNCERTIFIED']=float(np.hypot(drx,dry)*rough)
    (args.out/'v03_summary.json').write_text(json.dumps(summary,indent=2))
    print('SAVED:',csvfile)
    print('SAVED:',args.out/'v03_summary.json')
    print(json.dumps(summary,indent=2))

if __name__=='__main__':main()
