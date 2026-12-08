#!/usr/bin/env python3
"""ME696 v0.8: complete geometrically collision-free surface-following path.

IMPORTANT: kinematic feasibility, NOT a solved magnetic actuation / force balance.
Shows a continuous candidate motion path over an h=10t rectangular obstacle
with a strip of fixed ARC length, obstacle-avoidance clearance, and diagnostics.
It cannot certify physical traversal with the existing INJORA + magnet hardware.

Uses dense material-point sampling (default ds=0.01 mm), rather than the 12-node
magnetoelastic equilibrium discretization; the latter would underestimate
arc length through sharp turns. No estimated magnetic forces are used.
"""
import argparse,csv,json,numpy as np
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter


def make_path(L=3.7,t=.185,step_left=2.,step_width=.35,h=1.85,margin=.01,R=.11,ds=.005):
    """Piecewise C1 path: floor -> left wall -> step top -> right wall -> floor."""
    r=t/2;xl=step_left;xr=xl+step_width
    assert R>r and step_width+2*(r+margin)-2*R>0
    zfloor=r+margin; ztop=h+r+margin
    xwallL=xl-r-margin; xwallR=xr+r+margin
    pre_x=xl-5.; post_x=xr+7.
    x0=xwallL-R; z0=zfloor+R
    chunks=[]
    def line(a,b):
        a=np.array(a);b=np.array(b);length=np.linalg.norm(b-a)
        pts=a[None,:]+np.linspace(0,1,max(2,int(np.ceil(length/ds))+1))[:,None]*(b-a)[None,:]
        chunks.append(pts)
    def arc(cx,cz,ang0,ang1):
        count=max(2,int(np.ceil(abs(ang1-ang0)*R/ds))+1)
        aa=np.linspace(ang0,ang1,count)
        chunks.append(np.stack([cx+R*np.cos(aa),cz+R*np.sin(aa)],axis=1))
    line((pre_x,zfloor),(x0,zfloor))
    arc(x0,z0,-np.pi/2,0)
    line((xwallL,zfloor+R),(xwallL,ztop-R))
    arc(xwallL+R,ztop-R,np.pi,np.pi/2)
    line((xwallL+R,ztop),(xwallR-R,ztop))
    arc(xwallR-R,ztop-R,np.pi/2,0)
    line((xwallR,ztop-R),(xwallR,zfloor+R))
    arc(xwallR+R,zfloor+R,np.pi,3*np.pi/2)
    line((xwallR+R,zfloor),(post_x,zfloor))
    allpts=np.concatenate([chunks[0]]+[q[1:] for q in chunks[1:]],axis=0)
    seg=np.linalg.norm(np.diff(allpts,axis=0),axis=1)
    cum=np.r_[0,np.cumsum(seg)]
    return cum,allpts


def signed_rectangle_distance(x,z,left,right,height):
    midx=(left+right)/2; midz=height/2
    qx=np.abs(x-midx)-(right-left)/2
    qz=np.abs(z-midz)-height/2
    return np.hypot(np.maximum(qx,0),np.maximum(qz,0))+np.minimum(np.maximum(qx,qz),0)


def calculate(args):
    if args.height_mm < 10*args.thickness_mm-1e-10:raise ValueError('h must be >=10t')
    cum,track=make_path(args.strip_length_mm,args.thickness_mm,args.left_mm,args.width_mm,args.height_mm,args.clearance_mm,args.radius_mm)
    arc_s=np.linspace(0,args.strip_length_mm,int(np.ceil(args.strip_length_mm/args.material_spacing_mm))+1)
    begin=0.1;end=cum[-1]-args.strip_length_mm-.1
    ulist=np.linspace(begin,end,args.frames)
    xx=np.interp(ulist[:,None]+arc_s[None,:],cum,track[:,0]); zz=np.interp(ulist[:,None]+arc_s[None,:],cum,track[:,1])
    radius=args.thickness_mm/2
    floor_gaps=zz.min(axis=1)-radius
    box_gaps=signed_rectangle_distance(xx,zz,args.left_mm,args.left_mm+args.width_mm,args.height_mm).min(axis=1)-radius
    # these are solid-body clearance checks on dense centerline points, plus segment midpoint checks
    xmid=(xx[:,:-1]+xx[:,1:])/2;zmid=(zz[:,:-1]+zz[:,1:])/2
    box_mid=signed_rectangle_distance(xmid,zmid,args.left_mm,args.left_mm+args.width_mm,args.height_mm).min(axis=1)-radius
    box_gaps=np.minimum(box_gaps,box_mid)
    rear=xx.min(axis=1);front=xx.max(axis=1);cmx=xx.mean(axis=1);cmz=zz.mean(axis=1)
    above=(zz.max(axis=1)+radius>=args.height_mm)
    right_clear=rear-(args.left_mm+args.width_mm+radius)
    success=bool(np.all(box_gaps>=-1e-7) and np.all(floor_gaps>=-1e-7) and rear[0]<args.left_mm-radius and right_clear[-1]>0 and np.any(above))
    # local bending curvature based on polyline turning angle; source path has radius R
    peak_strain=args.thickness_mm/(2*args.radius_mm)
    summary=dict(model='v0.8 prescribed-C1-path kinematic trajectory (NOT magnetoelastic force-certified)',height_mm=args.height_mm,thickness_mm=args.thickness_mm,ratio_h_t=args.height_mm/args.thickness_mm,strip_arc_length_mm=args.strip_length_mm,frames=args.frames,material_point_spacing_mm=float(arc_s[1]-arc_s[0]),centerline_min_floor_gap_mm=float(floor_gaps.min()),centerline_min_obstacle_gap_mm=float(box_gaps.min()),initial_rear_mm=float(rear[0]),final_rear_mm=float(rear[-1]),obstacle_far_edge_mm=float(args.left_mm+args.width_mm),final_rear_clearance_mm=float(right_clear[-1]),com_x_displacement_mm=float(cmx[-1]-cmx[0]),com_z_displacement_mm=float(cmz[-1]-cmz[0]),max_upper_surface_mm=float((zz+radius).max()),maximum_geometric_bending_strain_estimate=float(peak_strain),geometry_traversal_passed=success,magnetic_force_balance_certified=False,contact_reaction_certified=False,passage_physically_demonstrated=False,actuation_note='Progress is prescribed as a geometric path parameter; rotor angle, magnet translation, normal forces, and friction are NOT solved.',limitations=['This is a collision-screened kinematic trajectory, not predicted spontaneous magnetic rolling or climbing','Finite-thickness represented by a circular centerline tube radius t/2','High curvature implies potentially excessive bending strain; verify material and actuation feasibility','No magnet field, gravity energy, contact force, torque, Coulomb friction or no-slip proof','Straight segments and circular arcs are tangent continuous but curvature discontinuities are present'])
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    with (out/'v08_motion_metrics.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['frame','progress_percent','com_x_mm','com_z_mm','rear_x_mm','front_x_mm','rear_clearance_past_step_mm','min_obstacle_gap_mm','min_floor_gap_mm','maximum_upper_surface_mm'])
        for i in range(args.frames):w.writerow([i,100*i/(args.frames-1),cmx[i],cmz[i],rear[i],front[i],right_clear[i],box_gaps[i],floor_gaps[i],zz[i].max()+radius])
    with (out/'v08_node_geometry.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['frame','progress_percent','node','x_mm','z_mm'])
        # 13 plotting sample nodes -- high density material-point checks done independently
        ids=np.round(np.linspace(0,len(arc_s)-1,13)).astype(int)
        for i in range(args.frames):
            for j,k in enumerate(ids):w.writerow([i,100*i/(args.frames-1),j,xx[i,k],zz[i,k]])
    with (out/'v08_kinematic_summary.json').open('w') as f:json.dump(summary,f,indent=2)
    figdir=Path(args.figures);figdir.mkdir(parents=True,exist_ok=True)
    def decorate(ax):
        from matplotlib.patches import Rectangle
        ax.add_patch(Rectangle((args.left_mm,0),args.width_mm,args.height_mm,fc='#a4b2bf',ec='#48566a',lw=1.6))
        ax.axhline(0,color='#404040',lw=1);ax.set_xlim(args.left_mm-3,args.left_mm+args.width_mm+3.5)
        ax.set_ylim(-.2,args.height_mm+1.3);ax.set_xlabel('X [mm]');ax.set_ylabel('Z [mm]');ax.set_aspect('equal',adjustable='box');ax.grid(alpha=.2)
    fig,ax=plt.subplots(figsize=(10,5));decorate(ax)
    for i in np.round(np.linspace(0,args.frames-1,9)).astype(int):
        ax.plot(xx[i],zz[i],lw=2,label=f'{100*i/(args.frames-1):.0f}%')
    ax.legend(ncol=5,fontsize=8);ax.set_title('v0.8 collision-screened inextensible-path crossing (kinematic ONLY)');fig.tight_layout();fig.savefig(figdir/'v08_traversal_poses.png',dpi=155);plt.close(fig)
    fig,axs=plt.subplots(2,1,figsize=(9,6),sharex=True)
    pct=np.linspace(0,100,args.frames)
    axs[0].plot(pct,cmx-cmx[0],label='COM X displacement');axs[0].plot(pct,cmz-cmz[0],label='COM Z displacement');axs[0].set_ylabel('Displacement [mm]');axs[0].legend();axs[0].grid(alpha=.2)
    axs[1].plot(pct,right_clear,label='Entire-strip clearance beyond far face');axs[1].axhline(0,c='k',ls='--');axs[1].set_ylabel('Clearance [mm]');axs[1].set_xlabel('Prescribed path progression [%]');axs[1].legend();axs[1].grid(alpha=.2)
    fig.tight_layout();fig.savefig(figdir/'v08_progress_metrics.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(figsize=(10,5));decorate(ax)
    curve,=ax.plot([],[],'-',color='#e46a42',lw=4,solid_capstyle='round');info=ax.text(.015,.95,'',transform=ax.transAxes,va='top',fontsize=10,bbox=dict(fc='white',alpha=.8,ec='none'))
    def update(i):
        curve.set_data(xx[i],zz[i]);info.set_text(f'Prescribed path: {100*i/(args.frames-1):.1f}%  |  far-edge rear clearance: {right_clear[i]:+.3f} mm')
        return curve,info
    ani=FuncAnimation(fig,update,frames=args.frames,interval=45,blit=True)
    ani.save(figdir/'v08_kinematic_traversal.gif',writer=PillowWriter(fps=20));plt.close(fig)
    print('=== v0.8 prescribed-path obstacle crossing: geometry only ===')
    print(json.dumps(summary,indent=2));print('SAVED',out,figdir)
    if not success:raise SystemExit('GEOMETRY VALIDATION FAILED: do not use as a crossing demonstration')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=Path('04_Obstacle_Traversal/results/v08_kinematic'))
    ap.add_argument('--figures',type=Path,default=Path('04_Obstacle_Traversal/figures/v08_kinematic'))
    ap.add_argument('--height-mm',type=float,default=1.85);ap.add_argument('--thickness-mm',type=float,default=.185)
    ap.add_argument('--strip-length-mm',type=float,default=3.7);ap.add_argument('--left-mm',type=float,default=2.)
    ap.add_argument('--width-mm',type=float,default=.35);ap.add_argument('--radius-mm',type=float,default=.11)
    ap.add_argument('--clearance-mm',type=float,default=.01);ap.add_argument('--frames',type=int,default=101)
    ap.add_argument('--material-spacing-mm',type=float,default=.01)
    args=ap.parse_args();calculate(args)
if __name__=='__main__':main()
