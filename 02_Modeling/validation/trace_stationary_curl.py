#!/usr/bin/env python3
"""ME696 qualitative/normalized stationary CURL shape validation.

Run from 02_Modeling: python3 validation/trace_stationary_curl.py
Requires numpy scipy matplotlib opencv-python and the existing model modules.
Manual user clicks are required: image reflections preclude dependable automatic segmentation.
No claim of absolute shape accuracy, scale or calibrated magnet alignment is made.
"""
from pathlib import Path
import csv
import json
import sys
import numpy as np
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
HERE = Path(__file__).resolve().parent
VIDEO = HERE / 'videos' / 'IMG_6054.MOV'
OUT = HERE / 'comparisons' / 'Experiment_01_Stationary_Curl'
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(ROOT / 'model'))


def get_frame(seconds=10.0):
    try:
        import cv2
    except ImportError as exc:
        raise SystemExit('OpenCV missing. Install with: python3 -m pip install opencv-python') from exc
    if not VIDEO.exists():
        raise SystemExit(f'Video not found: {VIDEO}\nCopy with: cp ~/Downloads/IMG_6054.MOV validation/videos/')
    cap = cv2.VideoCapture(str(VIDEO))
    if not cap.isOpened():
        raise SystemExit('Could not open MOV. Install a compatible OpenCV package or convert video to MP4.')
    cap.set(cv2.CAP_PROP_POS_MSEC, seconds*1000)
    ok, frame = cap.read()
    if not ok:
        cap.release()
        raise SystemExit(f'Could not read frame at {seconds} seconds')
    actual_seconds = cap.get(cv2.CAP_PROP_POS_MSEC)/1000
    cap.release()
    return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB), float(actual_seconds)


def normalized_curve(xy, n=120):
    xy = np.asarray(xy, dtype=float)
    ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    keep = np.r_[True, ds>1e-8]
    xy = xy[keep]
    if len(xy)<4:
        raise ValueError('At least four distinct points are required')
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    if s[-1] <= 0:
        raise ValueError('Traced curve is degenerate')
    u = np.linspace(0, 1, n)
    out = np.column_stack([np.interp(u, s/s[-1], xy[:,k]) for k in range(2)])
    return out / float(s[-1]), float(s[-1])


def align_rigid_no_reflection(source, target):
    """Translate and rotate, no reflection or relative scaling (both have unit arc length)."""
    a = source-source.mean(axis=0)
    b = target-target.mean(axis=0)
    U, _, VT = np.linalg.svd(a.T @ b)
    diag = np.diag([1.0, np.linalg.det(U @ VT)])
    R = U @ diag @ VT
    fit = a @ R + target.mean(axis=0)
    err = float(np.sqrt(np.mean(np.sum((fit-target)**2, axis=1))))
    return fit, err


def main():
    frame, actual_time = get_frame(10.0)
    print(f'Using frame at {actual_time:.2f} seconds. Resolution {frame.shape[1]}x{frame.shape[0]}.')
    print('STEP 1: Click TWO corners around the strip to zoom; press Enter after two clicks.')
    fig, ax = plt.subplots(figsize=(12, 7))
    ax.imshow(frame)
    ax.set_title('STEP 1: Click opposite corners around the CURL, then press Enter')
    ax.set_xlabel('Image pixels')
    ax.set_ylabel('Image pixels')
    fig.tight_layout()
    corners = plt.ginput(2, timeout=0)
    plt.close(fig)
    if len(corners)!=2:
        raise SystemExit('Cancelled: need exactly two crop corners')
    (x0,y0),(x1,y1)=corners
    h,w=frame.shape[:2]
    lo_x,hi_x=sorted((max(0,int(x0)),min(w,int(x1))))
    lo_y,hi_y=sorted((max(0,int(y0)),min(h,int(y1))))
    if (hi_x-lo_x)<30 or (hi_y-lo_y)<30:
        raise SystemExit('Crop too small. Run again and select a wider box.')
    crop=frame[lo_y:hi_y,lo_x:hi_x]
    print('STEP 2: Click 15-30 centerline points along the strip in anatomical order, from ONE tip to the OTHER.')
    print('Do not jump across the open space inside the C. Press Enter after last click.')
    fig, ax = plt.subplots(figsize=(10, 8))
    ax.imshow(crop)
    ax.set_title('STEP 2: Trace strip CENTERLINE, tip to tip; Enter when done')
    ax.set_xlabel('Crop pixel x')
    ax.set_ylabel('Crop pixel y')
    fig.tight_layout()
    clicks=np.asarray(plt.ginput(n=-1,timeout=0),dtype=float)
    plt.close(fig)
    if clicks.ndim!=2 or len(clicks)<8:
        raise SystemExit('Insufficient trace points (need at least 8). Run again.')
    # Convert to local 2D image coordinate with upward y.
    exp=np.column_stack((clicks[:,0], -clicks[:,1]))
    exp_norm,exp_len_pixels=normalized_curve(exp)
    try:
        from magnetic_strip import Parameters
        from free_translation_strip import SearchSettings, optimize_translation
    except ImportError as exc:
        raise SystemExit(f'Cannot import active model scripts: {exc}') from exc
    settings=SearchSettings(x_seeds_mm=(-2.0,0.0,2.0), theta_seeds_rad=(-1.4,-0.7,0.0,0.7,1.4),maxiter=1200)
    print('Solving 32-segment multistart equilibrium...')
    p=Parameters(segments=32)
    sol=optimize_translation(p,mode='dipole',settings=settings)
    if not sol['success']:
        raise SystemExit('Equilibrium optimization failed; no comparison generated')
    model=np.asarray(sol['nodes_m'],dtype=float)*1000.0
    model_norm,model_length_mm=normalized_curve(model)
    # Both arclength-normalized. Choose endpoint ordering (not a mirror reflection).
    forward,ef=align_rigid_no_reflection(model_norm,exp_norm)
    reverse,er=align_rigid_no_reflection(model_norm[::-1],exp_norm)
    fitted,error,order=(forward,ef,'forward') if ef<=er else (reverse,er,'reverse')
    with (OUT/'experiment_centerline_pixels.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['click_index','pixel_x_full_frame','pixel_y_full_frame'])
        for i,(x,y) in enumerate(clicks):
            writer.writerow([i,float(x+lo_x),float(y+lo_y)])
    with (OUT/'normalized_shape_comparison.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['normalized_arc_fraction','experimental_x','experimental_z','aligned_model_x','aligned_model_z'])
        for s,(x,z),(mx,mz) in zip(np.linspace(0,1,len(exp_norm)),exp_norm,fitted):
            writer.writerow([float(s),float(x),float(z),float(mx),float(mz)])
    import cv2
    cv2.imwrite(str(OUT/'selected_frame.png'), cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
    fig,axes=plt.subplots(1,2,figsize=(13,6))
    axes[0].imshow(crop)
    axes[0].plot(clicks[:,0],clicks[:,1],'-o',color='#00e6ca',lw=2,markersize=3)
    axes[0].set_title('Experiment: hand-traced centerline')
    axes[0].set_xlabel('Crop pixel x'); axes[0].set_ylabel('Crop pixel y')
    axes[1].plot(exp_norm[:,0],exp_norm[:,1],'-',label='Experimental trace',lw=2.5)
    axes[1].plot(fitted[:,0],fitted[:,1],'--',label='Model: 32 links (aligned)',lw=2)
    axes[1].set_aspect('equal',adjustable='datalim');axes[1].grid(alpha=.3)
    axes[1].set_xlabel('x / traced arc length');axes[1].set_ylabel('z / traced arc length')
    axes[1].set_title(f'Normalized RMSE = {error:.4f} (dimensionless)')
    axes[1].legend()
    fig.suptitle('ME696 stationary curl: exploratory shape comparison\nNOT mm-calibrated; model/experiment magnet x not verified',fontsize=12)
    fig.tight_layout();fig.savefig(OUT/'stationary_curl_shape_comparison.png',dpi=180)
    plt.close(fig)
    meta={
        'video':VIDEO.name,'requested_timestamp_s':10.0,'extracted_timestamp_s':actual_time,
        'assumption_magnet_stationary':True,'north_pole_up':True,
        'magnet_horizontal_alignment_measured':False,'absolute_image_scale_calibrated':False,
        'geometry_experimental_trace_method':'manual user click centerline, subject to perspective and occlusion',
        'alignment':'arc-length normalization, centroid translation, best planar rotation, no reflection; reverse endpoint order allowed',
        'model_segments':32,'model_magnet_angle_deg':90,'model_magnet_z_mm':-41.02,
        'model_equilibrium_x_mm':float(sol['x_mm']),
        'model_max_height_mm':float(np.max(sol['nodes_m'][:,1])*1000),
        'model_total_arclength_mm':model_length_mm,
        'experimental_trace_arclength_px':exp_len_pixels,
        'shape_normalized_rmse':error,'shape_rmse_units':'fraction of traced contour arc length',
        'model_order_used':order,'number_clicked_points':int(len(clicks)),
        'limitations':['Absolute height not measurable without scale','Unmatched physical magnet x position',
                       'Image through acrylic causes refraction/reflection','Manual clicked points uncertainty',
                       'Equilibrium of selected frame not independently confirmed']}
    (OUT/'comparison_metadata.json').write_text(json.dumps(meta,indent=2))
    print('SAVED:',OUT/'stationary_curl_shape_comparison.png')
    print('Normalized shape RMSE:',round(error,5),'(dimensionless; NOT mm)')
    print('Trace points:',len(clicks),'| Model x:',round(float(sol['x_mm']),4),'mm')
    print('Important: this is exploratory normalized shape similarity, not calibrated validation.')

if __name__=='__main__':
    main()
