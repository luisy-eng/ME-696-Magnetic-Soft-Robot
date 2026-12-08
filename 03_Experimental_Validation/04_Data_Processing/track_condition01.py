#!/usr/bin/env python3
"""Manual-assisted video point tracker for ME696, designed for Mac matplotlib GUI."""
import argparse, csv, json
from pathlib import Path
import cv2
import matplotlib.pyplot as plt
import numpy as np

p=argparse.ArgumentParser(description='Label visible strip center in sampled frames; no automatic false detections')
p.add_argument('--video',required=True)
p.add_argument('--out',default='.')
p.add_argument('--start',type=float,default=0)
p.add_argument('--duration',type=float,default=10)
p.add_argument('--step',type=float,default=0.5)
p.add_argument('--crop',default='0,0,1,1',help='Normalized x0,y0,x1,y1; e.g. .2,.3,.8,.9')
p.add_argument('--mm-per-pixel',type=float,default=None,help='Measured scale. Omit to retain pixel-only observations')
a=p.parse_args()
out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
video=cv2.VideoCapture(str(Path(a.video).expanduser()))
if not video.isOpened():raise SystemExit('Unable to open video')
fps=video.get(cv2.CAP_PROP_FPS); nframes=int(video.get(cv2.CAP_PROP_FRAME_COUNT)); w=int(video.get(3));h=int(video.get(4))
x0,y0,x1,y1=map(float,a.crop.split(','))
assert 0<=x0<x1<=1 and 0<=y0<y1<=1
left,top,right,bottom=map(int,(w*x0,h*y0,w*x1,h*y1))
rows=[]
print(f'VIDEO {w}x{h} fps={fps:.5f} frames={nframes} duration={nframes/fps:.3f}s')
print('Click the visually identified STRIP CENTER (not magnet or printed mark). Close a frame or press Enter to skip.')
for seconds in np.arange(a.start,min(a.start+a.duration,nframes/fps),a.step):
    idx=round(seconds*fps);video.set(cv2.CAP_PROP_POS_FRAMES,idx);ok,frame=video.read()
    if not ok:continue
    patch=cv2.cvtColor(frame[top:bottom,left:right],cv2.COLOR_BGR2RGB)
    fig,ax=plt.subplots(figsize=(10,7));ax.imshow(patch);ax.set_title(f'{seconds:.2f}s · frame {idx} | click strip center or press Enter to skip'); ax.axis('off')
    coords=plt.ginput(1,timeout=0,show_clicks=True)
    plt.close(fig)
    if coords:
        px,py=coords[0];px+=left;py+=top
        rows.append(dict(time_s=round(seconds,5),frame=idx,x_px=round(px,3),y_px=round(py,3),status='user_selected'))
    else: rows.append(dict(time_s=round(seconds,5),frame=idx,x_px='',y_px='',status='skipped'))
    print(f'{seconds:.2f}s: {rows[-1]["status"]}',flush=True)
    with (out/'condition01_track_pixels.csv').open('w',newline='') as f:
        dw=csv.DictWriter(f,fieldnames=['time_s','frame','x_px','y_px','status']);dw.writeheader();dw.writerows(rows)
video.release()
valid=[r for r in rows if r['status']=='user_selected']
summary={'video':str(a.video),'fps':fps,'source_width_px':w,'source_height_px':h,'sampled_count':len(rows),'tracked_count':len(valid),'calibration_mm_per_pixel':a.mm_per_pixel,'notes':'Manual image feature coordinates; top-down projected 2D; not automatically center of mass. Angle phase not calibrated.'}
if len(valid)>1:
    dx=valid[-1]['x_px']-valid[0]['x_px'];dy=valid[-1]['y_px']-valid[0]['y_px'];summary['first_to_last_dx_px']=dx;summary['first_to_last_dy_px']=dy
    if a.mm_per_pixel:
        summary['first_to_last_dx_mm']=dx*a.mm_per_pixel;summary['first_to_last_dy_mm']=dy*a.mm_per_pixel
        summary['first_to_last_image_plane_magnitude_mm']=(dx*dx+dy*dy)**.5*a.mm_per_pixel
    fig,ax=plt.subplots(figsize=(7,6));ax.plot([v['x_px'] for v in valid],[v['y_px'] for v in valid],'-o',ms=3)
    ax.invert_yaxis();ax.set_aspect('equal',adjustable='datalim');ax.set_xlabel('Frame x (pixels)');ax.set_ylabel('Frame y (pixels)');ax.set_title('Manually selected strip feature trajectory — unregistered camera frame');fig.tight_layout();fig.savefig(out/'condition01_track_plot.png',dpi=180);plt.close(fig)
(out/'condition01_tracking_summary.json').write_text(json.dumps(summary,indent=2))
print('SAVED:',out/'condition01_track_pixels.csv',out/'condition01_tracking_summary.json');print(json.dumps(summary,indent=2))
