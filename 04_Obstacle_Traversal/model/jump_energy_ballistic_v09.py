#!/usr/bin/env python3
"""ME696 v0.9: reproducible, reduced-order magnetic jump feasibility study.

NOT a force/contact-resolved proof of magnetic launch. Magnetic/elastic work
is converted to initial translational kinetic energy with an explicit assumed
conversion factor, then finite-body ballistic motion and collision are checked.
Based on Hu et al. 2018 Supplement S4.1--S4.9; not their measured sample.
"""
import argparse, csv, json, math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

G=9.80665
L=.0037; W=.0015; T=.000185; E=84500.; RHO=1800.; MS=62000.
RADIUS=T/2
N=61
STEP_H=10*T
STEP_X=0.; STEP_W=.00035
GAP=.04102
BR=1.45; MAGNET_SIDE=.01905

def parameters():
    vol=L*W*T
    mass=RHO*vol
    inertia=E*W*T**3/12
    tau=math.sqrt(mass*L**3/inertia) # characteristic, NOT a measured resonance period
    m_cube=(BR/MU0)*MAGNET_SIDE**3
    B_axis=MU0/(4*math.pi)*2*m_cube/GAP**3
    return dict(length_m=L,width_m=W,thickness_m=T,E_Pa=E,density_kg_m3=RHO,
        M_A_m=MS,mass_kg=mass,EI_N_m2=inertia,characteristic_time_s=tau,
        dipole_axis_field_T=B_axis,magnet_cube_dipole_A_m2=m_cube)
MU0=4*math.pi*1e-7

def arc_offsets():
    # Material length-preserving C arc (300 deg) as a rigid-in-flight shape.
    theta=np.linspace(-5*math.pi/6,5*math.pi/6,N)
    rr=L/(theta[-1]-theta[0])
    xx=rr*np.cos(theta); zz=rr*np.sin(theta)
    # set node mean to zero, so 'center' is discrete COM
    return np.column_stack((xx-np.mean(xx),zz-np.mean(zz))),rr

def rectangle_distance(xx,zz):
    # Signed distance of point to solid axis-aligned obstacle (negative inside)
    dx=max(STEP_X-xx, 0, xx-(STEP_X+STEP_W))
    dz=max(0-zz,0,zz-STEP_H)
    if dx or dz: return math.hypot(dx,dz)
    return -min(xx-STEP_X,STEP_X+STEP_W-xx,zz,STEP_H-zz)

def pose_min_gap(xyz):
    # Dense sampling of each segment; circular thickness proxy t/2.
    u=np.linspace(0,1,9)[None,:,None]
    p=xyz[:-1,None,:]*(1-u)+xyz[1:,None,:]*u
    xx=p[:,:,0];zz=p[:,:,1]
    dx=np.maximum(np.maximum(STEP_X-xx,xx-STEP_X-STEP_W),0)
    dz=np.maximum(np.maximum(-zz,zz-STEP_H),0)
    outside=np.hypot(dx,dz)
    inside=-np.minimum.reduce([xx-STEP_X,STEP_X+STEP_W-xx,zz,STEP_H-zz])
    signed=np.where((dx>0)|(dz>0),outside,inside)
    return float(np.min(signed)-RADIUS)

def energy_budget(B, efficiency, coupling, bend_release, tau_switch, pulse_factor):
    p=parameters()
    rr=L/(5*math.pi/3)
    E_bend=0.5*p['EI_N_m2']*L/rr**2
    E_magnetic=2*MS*(L*W*T)*B*coupling # upper-bound scaled coupling; unknown M(s)
    U_release=max(0., bend_release)*E_bend
    raw=E_magnetic+U_release
    # Rate screen is ONLY a heuristic, not derived from S4 or the user's magnetization map.
    dyn_factor=1/(1+(tau_switch/p['characteristic_time_s'])**2) if pulse_factor else 1.
    E_trans=max(0,efficiency)*raw*dyn_factor
    return dict(magnetic_work_proxy_J=E_magnetic,bending_stored_J=E_bend,
        assumed_bending_release_J=U_release,mechanical_energy_budget_J=raw,
        assumed_conversion_efficiency=efficiency,magnetic_coupling_fraction=coupling,
        dynamic_rate_factor=dyn_factor,launch_translation_energy_J=E_trans,
        switch_time_s=tau_switch, rate_screen_enabled=bool(pulse_factor))

def simulate(B, efficiency, coupling, bend_release, tau_switch, pulse_factor, angle, duration=.12, dt=.0001):
    offsets,rr=arc_offsets()
    p=parameters(); mass=p['mass_kg']
    eb=energy_budget(B,efficiency,coupling,bend_release,tau_switch,pulse_factor)
    speed=math.sqrt(max(0,2*eb['launch_translation_energy_J']/mass))
    vx=speed*math.cos(math.radians(angle)); vz=speed*math.sin(math.radians(angle))
    # Initially curled completely left of step, in gentle floor contact.
    x0=STEP_X-(offsets[:,0].max()+RADIUS+.0002)
    z0=RADIUS-offsets[:,1].min()+1e-6
    trace=[]; collision=False; landed=False; clear=False; first_impact=None
    t=0.
    frames=int(duration/dt)+1
    for i in range(frames):
        t=i*dt
        center=np.array([x0+vx*t, z0+vz*t-.5*G*t*t])
        pos=offsets+center
        obstacle_gap=pose_min_gap(pos)
        floor_gap=pos[:,1].min()-RADIUS
        rear_clearance=pos[:,0].min()-RADIUS-(STEP_X+STEP_W)
        full_clear=rear_clearance>0
        if obstacle_gap < -1e-9:
            collision=True
            first_impact={'time_s':t,'type':'obstacle','gap_m':obstacle_gap}
        if floor_gap < -1e-9:
            landed=True
            if first_impact is None:
                first_impact={'time_s':t,'type':'floor','gap_m':floor_gap}
        if full_clear and not collision and floor_gap>=-1e-9: clear=True
        trace.append(dict(t_s=t,com_x_m=center[0],com_z_m=center[1],vx_m_s=vx,
            vz_m_s=vz-G*t,front_x_m=pos[:,0].max()+RADIUS,
            rear_x_m=pos[:,0].min()-RADIUS,
            min_obstacle_gap_m=obstacle_gap,min_floor_gap_m=floor_gap,
            full_beyond_step=bool(full_clear),geometry_accepted=bool(not collision and floor_gap>=-1e-9)))
        if first_impact: break
    # Need full-body crossing before first collision/landing
    return eb,trace,dict(initial_speed_m_s=speed,launch_angle_deg=angle,
        apex_COM_rise_m=(vz**2)/(2*G),apex_COM_z_m=z0+(vz**2)/(2*G),
        reaches_far_side_before_impact=bool(clear),collision_with_step=bool(collision),
        first_impact=first_impact,simulated_time_s=trace[-1]['t_s'],
        min_obstacle_gap_m=min(r['min_obstacle_gap_m'] for r in trace),
        max_rear_x_m=max(r['rear_x_m'] for r in trace),
        final_state_entire_strip_beyond_step=bool(trace[-1]['full_beyond_step']),
        note='Conditional ballistic feasibility, not force-resolved magnetic takeoff'),offsets

def save_case(out,fig,tag,params):
    out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True)
    eb,trace,res,offsets=simulate(**params)
    with (out/f'{tag}_trace.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(trace[0]));w.writeheader();w.writerows(trace)
    record={'model':'ME696 v0.9 energy-bounded rigid-C ballistic screening','input':params,
        'constants':parameters(),'step_height_m':STEP_H,'step_thickness_ratio':STEP_H/T,
        'energy':eb,'outcome':res,
        'force_resolved_launch':False,'contact_impulse_resolved':False,
        'actual_servo_step_command_available':False,
        'paper_source':'Hu et al. Nature 2018 supplementary S4 (jumping analysis)'}
    (out/f'{tag}_summary.json').write_text(json.dumps(record,indent=2))
    # Plot selected actual positions (not sketched post hoc).
    fig1,ax=plt.subplots(figsize=(10,5.3));ax.add_patch(Rectangle((STEP_X*1000,0),STEP_W*1000,STEP_H*1000,fc='#d49f82',ec='#9d5d3d',alpha=.7,label='h=10t = 1.85 mm step'))
    ids=np.linspace(0,len(trace)-1,7,dtype=int)
    colors=plt.cm.viridis(np.linspace(.12,.90,len(ids)))
    for col,j in zip(colors,ids):
        r=trace[j];pos=offsets+np.array([r['com_x_m'],r['com_z_m']])
        ax.plot(pos[:,0]*1000,pos[:,1]*1000,color=col,lw=2,label=f"{r['t_s']*1000:.1f} ms")
    ax.axhline(0,color='black',lw=1);ax.set(xlabel='Global X (mm)',ylabel='Global Z (mm)',title=tag.replace('_',' ')+' | '+('CLEARANCE SCREEN PASS' if res['reaches_far_side_before_impact'] else 'NO COMPLETE CROSSING'))
    ax.set_aspect('equal',adjustable='box');ax.set_xlim(-3,4);ax.set_ylim(-.1,4.8);ax.grid(alpha=.25);ax.legend(fontsize=8,ncol=2,loc='upper right')
    fig1.tight_layout();fig1.savefig(fig/f'{tag}_poses.png',dpi=170);plt.close(fig1)
    return record

def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--out',type=Path,default=Path('04_Obstacle_Traversal/results/v09_jump'))
    a.add_argument('--figures',type=Path,default=Path('04_Obstacle_Traversal/figures/v09_jump'))
    a.add_argument('--B-mT',type=float,default=None)
    a.add_argument('--eta',type=float,default=.20)
    a.add_argument('--coupling',type=float,default=.20)
    a.add_argument('--bend-release',type=float,default=.15)
    a.add_argument('--angle',type=float,default=82)
    a.add_argument('--servo-rpm',type=float,default=14.742)
    a.add_argument('--fast-switch-ms',type=float,default=5.0)
    a.add_argument('--no-rate-screen',action='store_true')
    args=a.parse_args()
    p=parameters();B=(args.B_mT*.001 if args.B_mT is not None else p['dipole_axis_field_T'])
    servo_switch=(162/360)*60/args.servo_rpm
    basic=dict(B=B,efficiency=args.eta,coupling=args.coupling,bend_release=args.bend_release,angle=args.angle)
    rapid=save_case(args.out,args.figures,'rapid_field_switch_conditional',dict(**basic,tau_switch=args.fast_switch_ms/1000,pulse_factor=not args.no_rate_screen))
    slow=save_case(args.out,args.figures,'actual_servo_rate_screen',dict(**basic,tau_switch=servo_switch,pulse_factor=not args.no_rate_screen))
    # Show alternative efficiency needed to cross with idealized rapid command
    sensitivity=[]
    for eta in np.linspace(.1,.9,9):
        for theta in (65,75,80,82,85):
            _,_,r,_=simulate(B,float(eta),args.coupling,args.bend_release,args.fast_switch_ms/1000,not args.no_rate_screen,float(theta),dt=.0001)
            sensitivity.append({'eta':round(float(eta),4),'angle_deg':theta,'crosses':int(r['reaches_far_side_before_impact']),
                'apex_rise_mm':r['apex_COM_rise_m']*1000,'speed_m_s':r['initial_speed_m_s']})
    with (args.out/'sensitivity.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(sensitivity[0]));w.writeheader();w.writerows(sensitivity)
    success=[x for x in sensitivity if x['crosses']]
    timestep_checks=[]
    for dtime in (0.0002, 0.0001, 0.00005, 0.00002):
        _,tcheck,ck,_=simulate(**dict(basic,tau_switch=args.fast_switch_ms/1000,pulse_factor=not args.no_rate_screen),dt=dtime)
        timestep_checks.append({'step_s':dtime,'crosses':bool(ck['reaches_far_side_before_impact']),
           'minimum_gap_m':float(ck['min_obstacle_gap_m']),'first_event':ck['first_impact']})
    final={'model':'energy-bounded ballistic screening (NOT an impact dynamics solver)',
        'paper_comparison':'Hu et al. use a nominal STEP change of 162 degrees in field direction; 13.5 ms is time to ground impact, NOT reported field-switch duration. Fast-switch duration here is hypothetical.',
        'estimated_magnet_axis_field_mT':B*1000,'user_servo_162deg_time_s':servo_switch,
        'servo_duration_divided_by_paper_13p5ms_impact_latency':servo_switch/0.0135,
        'hypothetical_fast_switch_time_ms':args.fast_switch_ms,
        'rapid_case':rapid['outcome'],'servo_rate_case':slow['outcome'],
        'timestep_checks':timestep_checks,
        'number_rapid_success_in_sensitivity':len(success),
        'minimum_success_eta_rapid':min((x['eta'] for x in success),default=None),
        'rubric_traversal_magnetically_verified':False,
        'all_fast_launch_results_conditional_on_assumed_energy_and_launch_direction':True}
    (args.out/'v09_comparison.json').write_text(json.dumps(final,indent=2))
    print(json.dumps(final,indent=2))
    print('SAVED',args.out,'and',args.figures)
if __name__=='__main__':main()
