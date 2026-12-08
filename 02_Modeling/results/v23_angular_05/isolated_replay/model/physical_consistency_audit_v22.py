"""ME696 v0.22, read-only retrospective audit of reconstructed geometry.

Runs on a v0.21 wide CSV without importing or changing the solvers.
This screens nonlocal centerline clearance, ground gaps, shape continuity,
energy-component values under assumed parameters, and COM trajectory.
NOT coupled mechanical work, collision dynamics, rolling validation,
or a parameter/mesh convergence study.
"""
from __future__ import annotations
import argparse,csv,math
from pathlib import Path
import numpy as np

L_MM=3.7; WIDTH_MM=1.5; T_MM=0.185
E_PA=84500.; MAG_A_M=62000.; RHO=1800.; G=9.81
BR_T=1.42; CUBE_M=0.01905; MAG_X_M=0.00185; MAG_Z_M=-0.04102
BETA0=math.pi/4


def point_seg_dist(p,a,b):
    d=b-a
    t=np.clip(np.dot(p-a,d)/max(np.dot(d,d),1e-30),0,1)
    return float(np.linalg.norm(p-(a+t*d)))

def cross(a,b):return float(a[0]*b[1]-a[1]*b[0])

def intersection(a,b,c,d):
    r=b-a;s=d-c; den=cross(r,s);diff=c-a
    if abs(den)>1e-14:
        u=cross(diff,r)/den;t=cross(diff,s)/den
        return (-1e-10<=t<=1+1e-10 and -1e-10<=u<=1+1e-10)
    if abs(cross(diff,r))>1e-14:return False
    return (max(min(a[0],b[0]),min(c[0],d[0]))<=min(max(a[0],b[0]),max(c[0],d[0]))+1e-14 and
            max(min(a[1],b[1]),min(c[1],d[1]))<=min(max(a[1],b[1]),max(c[1],d[1]))+1e-14)

def nonlocal_clearance(p, separation=3):
    out=(math.inf,-1,-1,False)
    for i in range(len(p)-1):
        for j in range(i+separation,len(p)-1):
            a,b,c,d=p[i],p[i+1],p[j],p[j+1]
            hit=intersection(a,b,c,d)
            dist=0. if hit else min(point_seg_dist(a,c,d),point_seg_dist(b,c,d),point_seg_dist(c,a,b),point_seg_dist(d,a,b))
            if dist<out[0]:out=(dist,i,j,hit)
    return out

def energy_components(nodes_mm,angle_deg):
    """Same energy definitions/assumed parameters as magnetic_strip + v0.8.

    Requires 12 segments and reconstructs segment angle from the node coordinates.
    """
    p=nodes_mm*1e-3;delta=np.diff(p,axis=0);n=len(delta)
    ds=L_MM*1e-3/n
    theta=np.unwrap(np.arctan2(delta[:,1],delta[:,0]))
    EI=E_PA*(WIDTH_MM*1e-3)*(T_MM*1e-3)**3/12
    elastic=float(EI/(2*ds)*np.sum(np.diff(theta)**2))
    centers=.5*(p[:-1]+p[1:]);d=centers-np.array([MAG_X_M,MAG_Z_M]);r=np.linalg.norm(d,axis=1)
    rh=d/r[:,None]
    dipole=BR_T/(4*math.pi*1e-7)*CUBE_M**3*np.array([math.cos(math.radians(angle_deg)),math.sin(math.radians(angle_deg))])
    B=1e-7*(3*(rh@dipole)[:,None]*rh-dipole[None,:])/r[:,None]**3
    beta=2*math.pi*(np.arange(n)+.5)/n+BETA0
    dirs=np.column_stack([np.cos(theta+beta),np.sin(theta+beta)])
    magnetic=float(-MAG_A_M*(WIDTH_MM*1e-3)*(T_MM*1e-3)*ds*np.sum(dirs*B))
    gravity=float(RHO*(WIDTH_MM*1e-3)*(T_MM*1e-3)*ds*G*np.sum(centers[:,1]))
    return elastic,magnetic,gravity

def write_csv(path,rows):
    with open(path,'w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',default='results/v21_full_cycle_geometry.csv')
    ap.add_argument('--output-dir',default='results')
    ap.add_argument('--thickness-um',type=float,default=185.)
    ap.add_argument('--exclude-neighbor-gap',type=int,default=3,help='minimum segment index difference; default 3 (v0.14 convention)')
    args=ap.parse_args()
    path=Path(args.input)
    if not path.is_file():ap.error(f'No input CSV: {path}')
    if args.exclude_neighbor_gap<2:ap.error('exclude-neighbor-gap must be >=2')
    with path.open(newline='') as f:raw=list(csv.DictReader(f))
    if not raw:ap.error('Empty CSV')
    # Detect node columns explicitly; exclude anchor_x_mm.
    indices=[]
    while f'x{len(indices)}_mm' in raw[0] and f'z{len(indices)}_mm' in raw[0]:indices.append(len(indices))
    if len(indices)!=13:ap.error(f'Expected 13 nodes, found {len(indices)}')
    rr=[];coords=[];invalid=[]
    for i,row in enumerate(raw):
        try:
            p=np.array([[float(row[f'x{j}_mm']),float(row[f'z{j}_mm'])] for j in indices]);ang=float(row['angle_deg'])
            if not np.all(np.isfinite(p)) or not math.isfinite(ang):raise ValueError('nonfinite geometry or angle')
            if str(row.get('accepted','')).strip().lower() not in ('true','1'):raise ValueError('not accepted')
        except (ValueError,KeyError) as err:
            invalid.append((i,str(err)));continue
        coords.append(p)
        dist,j,k,hit=nonlocal_clearance(p,args.exclude_neighbor_gap)
        gaps_um=(p[:,1]-args.thickness_um/2000)*1000
        lengths=np.linalg.norm(np.diff(p,axis=0),axis=1)
        # Equal-length segments imply a mass-weighted mean of midpoints.
        com_mid=.5*(p[:-1]+p[1:]).mean(axis=0)
        elastic,magnetic,grav=energy_components(p,ang)
        rec=dict(angle_deg=ang,phase=row.get('phase',''),anchor=row.get('anchor',''),
                 com_x_mm=float(com_mid[0]),com_z_mm=float(com_mid[1]),
                 reported_com_error_um=float(np.linalg.norm(com_mid-np.array([float(row['com_x_mm']),float(row['com_z_mm'])]))*1000),
                 min_floor_gap_um=float(np.min(gaps_um)),
                 closest_nonlocal_segment_i=j,closest_nonlocal_segment_j=k,
                 centerline_clearance_um=dist*1000,nonlocal_centerline_intersection=hit,
                 below_thickness_screen=bool(dist*1000<args.thickness_um),
                 max_segment_length_error_um=float(np.max(np.abs(lengths-(L_MM/12)))*1000),
                 min_segment_length_mm=float(lengths.min()),max_segment_length_mm=float(lengths.max()),
                 elastic_energy_nJ=elastic*1e9,magnetic_energy_nJ=magnetic*1e9,
                 gravity_energy_nJ=grav*1e9,total_potential_nJ=(elastic+magnetic+grav)*1e9,
                 distance_from_cube_center_mm=float(np.min(np.linalg.norm(.5*(p[:-1]+p[1:])-np.array([MAG_X_M*1000,MAG_Z_M*1000]),axis=1))))
        rr.append(rec)
    if not rr:ap.error(f'No accepted states; first issues: {invalid[:3]}')
    out=Path(args.output_dir);out.mkdir(parents=True,exist_ok=True)
    state_list=[]
    for i,r in enumerate(rr):
        r=dict(r)
        if i==0:
            r['delta_angle_deg']=0.;r['delta_com_x_um']=0.;r['max_corresponding_node_step_um']=0.;r['anchor_switched']=False
        else:
            r['delta_angle_deg']=r['angle_deg']-rr[i-1]['angle_deg']
            r['delta_com_x_um']=(r['com_x_mm']-rr[i-1]['com_x_mm'])*1000
            r['max_corresponding_node_step_um']=float(np.max(np.linalg.norm(coords[i]-coords[i-1],axis=1))*1000)
            r['anchor_switched']=str(r['anchor'])!=str(rr[i-1]['anchor'])
        state_list.append(r)
    write_csv(out/'v22_consistency_states.csv',state_list)
    arr=lambda key:np.array([r[key] for r in state_list],dtype=float)
    coll=[r for r in state_list if r['nonlocal_centerline_intersection']]
    thin=[r for r in state_list if r['below_thickness_screen']]
    idxmin=int(np.argmin(arr('centerline_clearance_um')))
    angle_errors=[r for r in state_list if r['delta_angle_deg']<0]
    stepmax=int(np.argmax(arr('max_corresponding_node_step_um')))
    potential=arr('total_potential_nJ')
    summary=[('states',len(rr)),('start_angle_deg',rr[0]['angle_deg']),('end_angle_deg',rr[-1]['angle_deg']),
             ('com_delta_x_mm',rr[-1]['com_x_mm']-rr[0]['com_x_mm']),('com_delta_z_mm',rr[-1]['com_z_mm']-rr[0]['com_z_mm']),
             ('max_com_reconstruction_error_um',float(arr('reported_com_error_um').max())),
             ('minimum_centerline_clearance_um',float(arr('centerline_clearance_um').min())),('closest_pair',f"{rr[idxmin]['closest_nonlocal_segment_i']}-{rr[idxmin]['closest_nonlocal_segment_j']}"),
             ('closest_pair_angle_deg',rr[idxmin]['angle_deg']),('centerline_intersection_states',len(coll)),
             ('below_nominal_thickness_states',len(thin)),('min_floor_gap_um',float(arr('min_floor_gap_um').min())),
             ('max_segment_length_error_um',float(arr('max_segment_length_error_um').max())),
             ('max_corresponding_node_step_um',float(arr('max_corresponding_node_step_um').max())),
             ('max_node_step_at_angle_deg',state_list[stepmax]['angle_deg']),
             ('negative_angle_step_count',len(angle_errors)),
             ('elastic_energy_nJ_min',float(arr('elastic_energy_nJ').min())),('elastic_energy_nJ_max',float(arr('elastic_energy_nJ').max())),
             ('magnetic_energy_nJ_min',float(arr('magnetic_energy_nJ').min())),('magnetic_energy_nJ_max',float(arr('magnetic_energy_nJ').max())),
             ('gravity_energy_nJ_min',float(arr('gravity_energy_nJ').min())),('gravity_energy_nJ_max',float(arr('gravity_energy_nJ').max())),
             ('total_potential_nJ_start',float(potential[0])),('total_potential_nJ_end',float(potential[-1])),
             ('no_work_balance_available',True),('friction_coeff_assumed',0.35),('friction_force_history_available',False),
             ('finite_thickness_collision_certified',False),('mesh_convergence_tested',False),('parameter_sensitivity_tested',False),('rolling_physics_validated',False)]
    with open(out/'v22_consistency_summary.csv','w',newline='') as f:
        w=csv.writer(f);w.writerow(['metric','value']);w.writerows(summary)
    print('=== ME696 v0.22 READ-ONLY CONSISTENCY AUDIT ===')
    for k,v in summary:print(f'{k}: {v}')
    if invalid:print('INVALID ROWS:',invalid[:10])
    print('WARNING: nonlocal clearance tests centerline segments >=3 apart; not full finite-thickness shell collision.')
    print('WARNING: potential components are state functions, NOT an energy/work dissipation balance.')
    print('WARNING: friction coefficient and material/magnet parameters are assumed; no mesh convergence tested.')
    print('SAVED:',out/'v22_consistency_states.csv',out/'v22_consistency_summary.csv')

if __name__=='__main__':main()
