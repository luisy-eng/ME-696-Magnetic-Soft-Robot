#!/usr/bin/env python3
"""ME696 v0.4: multi-landmark video stabilization, diagnostic only.

Select 8+ stationary, high-contrast features in/near the strip's support plane
in first reviewed frame. LK tracks across intervening frames. RANSAC fits a
homography to map later frames back to the first. Reject unreliable frames.
Do NOT interpret resulting pixels as certified physical displacement.
"""
import argparse,csv,json
from pathlib import Path
import cv2
import numpy as np


def read_points(csv_path):
    with csv_path.open(newline='') as f: rows=list(csv.DictReader(f))
    result=[]
    for row in rows:
        try:
            t=float(row['time_s']); x=float(row['strip_x_px']);y=float(row['strip_y_px'])
            if np.isfinite([t,x,y]).all():result.append((t,x,y))
        except (ValueError,KeyError,TypeError):pass
    return sorted(result)


def gray_at(frame,scale):
    if scale!=1:frame=cv2.resize(frame,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)


def pick_landmarks(frame,scale):
    view=cv2.resize(frame,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA)
    pts=[];name='ME696 v04: select 8+ FIXED landmarks, ENTER confirm; R undo; ESC abort'
    cv2.namedWindow(name,cv2.WINDOW_NORMAL)
    def mouse(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN:pts.append((float(x),float(y)))
    cv2.setMouseCallback(name,mouse)
    while True:
        img=view.copy()
        for i,(x,y) in enumerate(pts):
            cv2.circle(img,(round(x),round(y)),7,(0,255,0),2)
            cv2.putText(img,str(i+1),(round(x)+8,round(y)-8),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,0),2)
        cv2.putText(img,f'{len(pts)} landmarks: SAME rigid plane; avoid strip/dish reflections',
                    (15,35),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,0,255),2)
        cv2.imshow(name,img)
        k=cv2.waitKey(30)&0xff
        if k in (13,10) and len(pts)>=8:break
        if k in (ord('r'),8,127) and pts:pts.pop()
        if k in (27,ord('q')):cv2.destroyAllWindows();raise SystemExit('Canceled')
    cv2.destroyAllWindows()
    return np.array(pts,dtype=np.float32).reshape(-1,1,2)


def register(args):
    args.out.mkdir(parents=True,exist_ok=True)
    dest=args.out/'v04_registered_track.csv'
    if dest.exists():raise SystemExit(f'Won\'t overwrite: {dest}. Choose a fresh --out.')
    track=read_points(args.track)
    if len(track)<2:raise SystemExit('Need 2+ v03 strip samples')
    cap=cv2.VideoCapture(str(args.video))
    if not cap.isOpened():raise SystemExit(f'Cannot open {args.video}')
    fps=cap.get(cv2.CAP_PROP_FPS)
    if fps<=0:raise SystemExit('Invalid video frame rate')
    first=int(round(track[0][0]*fps)); last=int(round(track[-1][0]*fps))
    cap.set(cv2.CAP_PROP_POS_FRAMES,first)
    ok,frame=cap.read()
    if not ok:raise SystemExit('Cannot decode first tracked frame')
    scale=args.scale
    original=pick_landmarks(frame,scale)
    n=len(original)
    active=np.ones(n,dtype=bool)
    prev_gray=gray_at(frame,scale)
    moving=original.copy()
    initial=original.reshape(-1,2).copy()
    byframe={int(round(t*fps)):(t,x,y) for t,x,y in track}
    results=[]; fitted=0
    criteria=dict(winSize=(31,31),maxLevel=4,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,30,.01))
    for idx in range(first,last+1):
        if idx>first:
            ok,frame=cap.read()
            if not ok:break
            if (idx-first)%args.frame_stride!=0 and idx not in byframe:continue
            current_gray=gray_at(frame,scale)
            ids=np.flatnonzero(active)
            if len(ids)>=4:
                p0=moving[ids]
                p1,st,_=cv2.calcOpticalFlowPyrLK(prev_gray,current_gray,p0,None,**criteria)
                if p1 is not None:
                    back,backst,_=cv2.calcOpticalFlowPyrLK(current_gray,prev_gray,p1,None,**criteria)
                    good=(st[:,0]>0)&(backst[:,0]>0)&(np.linalg.norm((p0-back).reshape(-1,2),axis=1)<args.max_fb_px)
                    active[ids[~good]]=False
                    moving[ids[good]]=p1[good]
                else:active[ids]=False
            prev_gray=current_gray
        if idx not in byframe:continue
        t,x,y=byframe[idx]
        ids=np.flatnonzero(active)
        record={'time_s':t,'frame':idx,'strip_x_px':x,'strip_y_px':y,
                'n_landmarks':len(ids),'n_inliers':0,'median_reproj_px':None,
                'registered_x_px':None,'registered_y_px':None,'status':'rejected'}
        if len(ids)>=args.min_landmarks:
            src=moving[ids].reshape(-1,2)
            dst=initial[ids]
            H,mask=cv2.findHomography(src,dst,cv2.RANSAC,args.ransac_px)
            if H is not None and mask is not None:
                inliers=mask[:,0].astype(bool)
                predicted=cv2.perspectiveTransform(src.reshape(-1,1,2),H).reshape(-1,2)
                reproj=np.linalg.norm(predicted[inliers]-dst[inliers],axis=1)
                median=float(np.median(reproj)) if len(reproj) else float('inf')
                record['n_inliers']=int(inliers.sum());record['median_reproj_px']=median/scale
                if inliers.sum()>=args.min_landmarks and median<=args.max_reproj_px:
                    xy=np.array([[[x*scale,y*scale]]],dtype=np.float32)
                    u,v=cv2.perspectiveTransform(xy,H)[0,0]/scale
                    record.update(registered_x_px=float(u),registered_y_px=float(v),status='accepted')
                    fitted+=1
        results.append(record)
        if args.debug_frames:
            vis=cv2.resize(frame,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA)
            for j in np.flatnonzero(active):
                u,v=moving[j,0];cv2.circle(vis,(round(u),round(v)),6,(0,255,0),2)
            cv2.circle(vis,(round(x*scale),round(y*scale)),12,(0,0,255),2)
            cv2.putText(vis,f'{t:.2f}s {record["status"]} inliers={record["n_inliers"]}',(10,40),cv2.FONT_HERSHEY_SIMPLEX,.8,(255,0,0),2)
            cv2.imwrite(str(args.out/f'v04_{t:.2f}s.jpg'),vis)
        print(f'{t:.2f}s {record["status"]} active={len(ids)} inliers={record["n_inliers"]} error={record["median_reproj_px"]}')
    cap.release()
    if not results:raise SystemExit('No sampled points processed')
    fields=list(results[0])
    with dest.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(results)
    accepted=[r for r in results if r['status']=='accepted']
    summary={'method':'LK multiple fixed landmarks + RANSAC planar homography, manually reviewed strip centers',
             'selected_landmarks':n,'total_samples':len(results),'accepted_samples':len(accepted),
             'scale_factor_for_processing':scale,'limitations':['Reference features must be on same stationary plane as strip; parallax otherwise biases results',
                 'Tracking errors, rolling deformation, and optical distortion remain','Magnet angular phase and one-revolution interval unverified',
                 'No certified mm displacement or model error']}
    if len(accepted)>=2:
        a,b=accepted[0],accepted[-1]
        dx=b['registered_x_px']-a['registered_x_px'];dy=b['registered_y_px']-a['registered_y_px']
        summary['first_last_accepted']={'start_s':a['time_s'],'end_s':b['time_s'],
                                         'dx_px':dx,'dy_px':dy,'magnitude_px':float(np.hypot(dx,dy))}
    (args.out/'v04_summary.json').write_text(json.dumps(summary,indent=2))
    print('SAVED:',dest,args.out/'v04_summary.json');print(json.dumps(summary,indent=2))


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--video',type=Path,required=True)
    ap.add_argument('--track',type=Path,required=True,help='v03_reviewed_points.csv')
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--scale',type=float,default=.5)
    ap.add_argument('--frame-stride',type=int,default=1)
    ap.add_argument('--min-landmarks',type=int,default=6)
    ap.add_argument('--max-fb-px',type=float,default=2.5,help='Forward-backward tracking error in downsized pixels')
    ap.add_argument('--ransac-px',type=float,default=3.0)
    ap.add_argument('--max-reproj-px',type=float,default=3.0)
    ap.add_argument('--debug-frames',action='store_true')
    args=ap.parse_args()
    if not 0<args.scale<=1 or args.frame_stride<1 or args.min_landmarks<4:ap.error('Invalid scale / frame stride / min landmarks')
    register(args)
if __name__=='__main__':main()
