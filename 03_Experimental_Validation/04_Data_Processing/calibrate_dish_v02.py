#!/usr/bin/env python3
"""ME696: manual multi-point OUTER-rim ellipse calibration and tracked-point conversion.

Assumes the outer dish rim is circular, approximately parallel to strip plane,
and that the observed ellipse is mainly due to orthographic camera tilt.
The result is an approximate planar metric, NOT a camera calibration.
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np


def geometry(points, diameter_mm):
    pts = np.asarray(points, dtype=np.float32)
    if len(pts) < 5:
        raise ValueError('At least five rim points are required')
    (cx, cy), (axis1, axis2), angle = cv2.fitEllipse(pts.reshape(-1, 1, 2))
    # OpenCV fitEllipse angle corresponds to the first returned axis (axis1).
    # Crucial v0.2 fix: map axis1/axis2 directions consistently.
    th = np.deg2rad(angle)
    dir1 = np.array([np.cos(th), np.sin(th)], dtype=float)
    dir2 = np.array([-np.sin(th), np.cos(th)], dtype=float)
    if axis1 >= axis2:
        major, minor, major_dir, minor_dir = axis1, axis2, dir1, dir2
    else:
        major, minor, major_dir, minor_dir = axis2, axis1, dir2, dir1
    # Normalization using principal-axis chord length.
    center = np.array([cx,cy], dtype=float)
    scale_major = diameter_mm / major
    scale_minor = diameter_mm / minor
    return {'center': center, 'major_px': float(major), 'minor_px': float(minor),
            'major_dir': major_dir, 'minor_dir': minor_dir,
            'scale_major_mm_px': float(scale_major), 'scale_minor_mm_px': float(scale_minor),
            'ellipse_angle_opencv_deg': float(angle)}


def transform(points, g):
    d = np.asarray(points, float)-g['center']
    return np.column_stack((d @ g['major_dir'] * g['scale_major_mm_px'],
                            d @ g['minor_dir'] * g['scale_minor_mm_px']))


def main():
    p = argparse.ArgumentParser(description='Click 8+ points on OUTER petri-dish rim in MOV, fit ellipse, convert existing tracked CSV')
    p.add_argument('--video', required=True)
    p.add_argument('--track', required=True, help='Existing condition01_track_pixels.csv')
    p.add_argument('--out', required=True)
    p.add_argument('--diameter-mm', type=float, default=59.66)
    p.add_argument('--time-s', type=float, default=2.0)
    p.add_argument('--display-width', type=int, default=1050)
    p.add_argument('--points-json', help='Optional JSON containing original-pixel rim points [[x,y],...] to rerun without GUI')
    a = p.parse_args()
    if a.diameter_mm <= 0: p.error('Diameter must be positive')
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(str(Path(a.video).expanduser()))
    if not cap.isOpened(): p.error('Cannot open video: check the path and codec')
    fps = cap.get(cv2.CAP_PROP_FPS)
    cap.set(cv2.CAP_PROP_POS_FRAMES, round(a.time_s * fps))
    ok, frame = cap.read(); cap.release()
    if not ok: p.error('Could not extract calibration frame')
    H,W = frame.shape[:2]
    ratio = min(1.0, a.display_width / W)
    shown = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
                       (round(W*ratio),round(H*ratio)),interpolation=cv2.INTER_AREA)
    if a.points_json:
        rim_pts = np.asarray(json.loads(Path(a.points_json).read_text()), dtype=float)
    else:
        print('Click at least 8 points ON THE OUTSIDE EDGE OF THE DISH TOP RIM, spaced around the visible circle.')
        print('Do not click the inner ring, bottom ring, tape, shadow, or strip. Press ENTER when finished.')
        fig, ax = plt.subplots(figsize=(9, 14))
        ax.imshow(shown); ax.set_title('CLICK OUTER TOP RIM · >=8 points · Enter to finish')
        ax.axis('off'); plt.tight_layout()
        picked = plt.ginput(n=-1, timeout=0, show_clicks=True)
        plt.close(fig)
        rim_pts = np.array(picked,dtype=float)/ratio
    if len(rim_pts) < 8: p.error(f'Only {len(rim_pts)} rim points selected; choose at least 8')
    g = geometry(rim_pts, a.diameter_mm)
    # residual: normalize selected rim coords to fitted unit ellipse, report radial deviations
    coords = transform(rim_pts,g)
    radial = np.linalg.norm(coords,axis=1)
    resid_mm = radial - a.diameter_mm/2
    residual_rms = float(np.sqrt(np.mean(resid_mm**2)))
    # Read existing tracked points: preserve skips and timestamps, no need to redo clicks
    trackpath = Path(a.track)
    if not trackpath.exists(): p.error(f'Track file missing: {trackpath}')
    with trackpath.open(newline='') as f: rows=list(csv.DictReader(f))
    transformed = []
    for r in rows:
        o = {'time_s': r.get('time_s',''), 'frame': r.get('frame',''),
             'status': r.get('status','')}
        if r.get('x_px','') and r.get('y_px',''):
            x=float(r['x_px']);y=float(r['y_px'])
            xy=transform([[x,y]],g)[0]
            o.update(x_px=x,y_px=y,major_axis_mm=float(xy[0]),minor_axis_mm=float(xy[1]))
        else:
            o.update(x_px='',y_px='',major_axis_mm='',minor_axis_mm='')
        transformed.append(o)
    with (out/'condition01_track_approx_mm.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['time_s','frame','status','x_px','y_px','major_axis_mm','minor_axis_mm'])
        writer.writeheader(); writer.writerows(transformed)
    good=[r for r in transformed if r['major_axis_mm'] != '']
    net = None
    if len(good)>=2:
        dp=np.array([good[-1]['major_axis_mm']-good[0]['major_axis_mm'],
                     good[-1]['minor_axis_mm']-good[0]['minor_axis_mm']])
        net={'first_time_s':float(good[0]['time_s']), 'last_time_s':float(good[-1]['time_s']),
             'major_axis_dx_mm':float(dp[0]), 'minor_axis_dy_mm':float(dp[1]),
             'net_image_plane_mm_approx':float(np.linalg.norm(dp))}
    summary = {
        'calibration_type':'v02 corrected OpenCV ellipse axes; orthographic tilt approximation',
        'rim_diameter_mm': a.diameter_mm,'video_resolution_px':[W,H],
        'calibration_frame_time_s': a.time_s,
        'rim_clicks':len(rim_pts), 'fit_major_diameter_px':g['major_px'],
        'fit_minor_diameter_px':g['minor_px'],'ellipse_axis_ratio':g['minor_px']/g['major_px'],
        'major_mm_per_px':g['scale_major_mm_px'],
        'minor_mm_per_px':g['scale_minor_mm_px'],
        'outer_rim_radial_fit_rms_mm':residual_rms,
        'tracked_count':len(good), 'net_displacement':net,
        'warning':'Approximate 2D projected displacement of a manually picked feature; NOT verified COM or per-revolution displacement. Camera perspective, lens distortion and dish rim vs strip height are not calibrated. Magnet phase unknown. Do not compute model error yet.'
    }
    (out/'dish_calibration_summary.json').write_text(json.dumps(summary,indent=2))
    (out/'outer_rim_points_full_resolution.json').write_text(json.dumps(rim_pts.tolist(),indent=2))
    # Annotate at full resolution for review
    overlay=frame.copy()
    for pt in rim_pts:
        cv2.circle(overlay,tuple(np.rint(pt).astype(int)),7,(0,0,255),-1)
    cx,cy=g['center']
    cv2.ellipse(overlay,(int(round(cx)),int(round(cy))),
                (int(round(g['major_px']/2)),int(round(g['minor_px']/2))),
                float(np.degrees(np.arctan2(g['major_dir'][1],g['major_dir'][0]))),
                0,360,(0,255,0),5)
    cv2.imwrite(str(out/'dish_outer_rim_fit.jpg'),cv2.resize(overlay,(round(W*ratio),round(H*ratio))))
    print('SAVED:',out/'dish_calibration_summary.json')
    print('SAVED:',out/'condition01_track_approx_mm.csv')
    print('SAVED:',out/'dish_outer_rim_fit.jpg')
    print(json.dumps(summary,indent=2))

if __name__=='__main__': main()
