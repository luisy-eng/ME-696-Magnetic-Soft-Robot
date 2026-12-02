"""ME 696 Step 4B — contact-resolved virtual field-gradient obstacle exploration.

This is a *separate hypothetical actuation model*, NOT a simulation of the supplied
single N52 cube or a calibrated prediction of the supplied robot.

Rigid-envelope approximation: the shape of a 16-link sheet is first relaxed by
Step 2F at the specified initial conditions. Its curvature and magnetization
vectors are then frozen while its center translates in the x-z plane.

A commanded local, curl-free and divergence-free (2D) linear field
    B_x = a(t) x + b(t) z
    B_z = b(t) x - a(t) z
has grad B = [[a,b],[b,-a]]. Choose a and b such that the *net sheet dipole*
feels the commanded x and z force-equivalent gradients gx(t), gz(t):
    F = grad(m dot B) = (grad B) @ m_eff = |m_eff| [gx,gz].
This is an idealized, feedback-oriented programmable-coil gradient (not a single
rotating cube). Both shape and magnetization magnitude affect the force.

Translation follows m r_ddot = F_magnetic - c r_dot - m g zhat + F_contact.
Contact is approximated by thickness-radius disks sampled along each segment,
with nonpenetration on the floor and the rectangular step enforced by
sequential swept-axis collision tests. Normal restitution = 0; a Coulomb
sliding/sticking threshold is approximated for horizontal motion in contact.

Limitations: no real magnetic coil design/field limits, no hydrodynamics, no
rotation or deformation during flight, no exact continuous segment-wall
contact, no self-contact, no calibrated drag/friction/magnetization. A generated
success is a conditional prediction in this reduced-order model only.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .coupled_rolling import CoupledSettings, relax_shape
from .deformation import SheetParameters, magnetization_moments


@dataclass(frozen=True)
class ObstacleSettings:
    duration_s: float = 8.0
    obstacle_ratio: float = 10.0
    lift_gradient_t_m: float = 4.5
    drive_gradient_t_m: float = 1.4
    lift_pulse_s: float = 0.18
    drive_pulse_s: float = 0.85
    linear_drag_n_s_m: float = 1.3e-3
    friction_coefficient: float = 0.50
    density_kg_m3: float = 1500.0
    dt_s: float = .001
    frame_count: int = 161
    obstacle_x0_mm: float = 3.10
    obstacle_width_mm: float = 1.35


def drive_envelope(t: float, stop: float, edge: float = .012) -> float:
    """Piecewise-linear command ramp; external drive is prescribed, robot is not."""
    if stop <= 0 or t >= stop: return 0.0
    return min(1.0, t / edge, (stop-t) / edge)


def sample_centerline(nodes_xz_m: np.ndarray, divisions: int = 4) -> np.ndarray:
    """Sample interior of each segment (bead envelope, not exact capsule CCD)."""
    a = np.asarray(nodes_xz_m, dtype=float)
    return np.vstack([(a[:-1,None,:] + (a[1:]-a[:-1])[:,None,:] *
                        np.linspace(0,1,divisions,endpoint=False)[None,:,None]).reshape(-1,2),
                      a[-1:]])


def gradient_tensor(m_eff: np.ndarray, gx: float, gz: float) -> np.ndarray:
    """Symmetric, trace-zero gradient with G @ m_eff = |m_eff|*[gx,gz]."""
    norm = float(np.linalg.norm(m_eff))
    if norm <= 1e-30: return np.zeros((2, 2))
    ux, uz = m_eff / norm
    a = gx*ux - gz*uz
    b = gx*uz + gz*ux
    return np.array([[a,b],[b,-a]], dtype=float)


def solve_obstacle_study(p: SheetParameters, v: dict) -> dict:
    s = ObstacleSettings(
        duration_s=float(v['duration_s']), obstacle_ratio=float(v['obstacle_ratio']),
        lift_gradient_t_m=float(v.get('lift_gradient_t_m', 4.5)),
        drive_gradient_t_m=float(v.get('drive_gradient_t_m', 1.4)),
        lift_pulse_s=float(v.get('lift_pulse_s', .18)),
        drive_pulse_s=float(v.get('drive_pulse_s', .85)),
        dt_s=float(v.get('integration_dt_s', .001)),
    )
    if s.lift_pulse_s >= s.duration_s or s.drive_pulse_s >= s.duration_s:
        raise ValueError('Magnetic pulse durations must be less than simulation duration')
    if s.obstacle_ratio < 10 or s.obstacle_x0_mm <= 0:
        raise ValueError('Obstacle requires h >= 10t and positive start coordinate')
    if not (0.0002 <= s.dt_s <= 0.003):
        raise ValueError('Integration time step must be in [0.0002, 0.003] seconds')

    # Initial curvature is the same assumed Step 2F equilibrium as the flat model.
    # Note: field used to establish this initial shape is NOT the later virtual drive.
    init_settings = CoupledSettings(magnet_distance_mm=float(v['distance_mm']),
                                    magnet_turn_deg=0.,duration_s=s.duration_s,
                                    n_steps=11,solver_maxiter=120)
    shape = relax_shape(p, init_settings, 0., 0.)
    initial_nodes = shape['nodes_m'][:, [0,2]]
    q = shape['theta_rad']
    mids0 = (initial_nodes[1:] + initial_nodes[:-1]) * .5
    moments = magnetization_moments(q, p)[:, [0,2]]
    m_eff = moments.sum(axis=0)
    m_norm = float(np.linalg.norm(m_eff))
    profile_norm = p.magnetization_a_per_m * p.width_m * p.thickness_m * p.ds

    # x and z are translations relative to the initial Step2F relaxed pose.
    # The initial shape is already placed at the floor at z >= thickness/2.
    sample_rel = sample_centerline(initial_nodes)
    radius = p.thickness_m / 2
    x0 = s.obstacle_x0_mm*1e-3
    x1 = x0 + s.obstacle_width_mm*1e-3
    h = s.obstacle_ratio*p.thickness_m
    mass = s.density_kg_m3*p.length_m*p.width_m*p.thickness_m
    floor_tol = 2e-8
    duration = s.duration_s
    x = 0.0; z = 0.0; vx = 0.0; vz = 0.0
    peak_z = float(np.max(initial_nodes[:,1]))
    peak_clearance = float(np.min(initial_nodes[:,1])-radius)
    wall_collisions = 0; top_collisions = 0
    touched_obstacle_corridor = False
    did_clear = False
    clearance_time = None
    min_clearance = 1e3

    def allowed(tx, tz):
        xx = sample_rel[:,0]+tx
        zz = sample_rel[:,1]+tz
        if float(np.min(zz)) < radius - floor_tol:
            return False
        into = ((xx > x0-radius+floor_tol) & (xx < x1+radius-floor_tol) &
                (zz < h+radius-floor_tol) & (zz > -radius+floor_tol))
        return not bool(np.any(into))

    def sweep(old, wanted, fixed, axis):
        if wanted == old: return old,False
        make = (lambda u: allowed(u,fixed)) if axis=='x' else (lambda u: allowed(fixed,u))
        if make(wanted): return wanted,False
        if not make(old):
            raise RuntimeError('Contact solver started inside an obstacle')
        lo=0.;hi=1.
        for _ in range(24):
            mid=.5*(lo+hi)
            if make(old+(wanted-old)*mid): lo=mid
            else: hi=mid
        return old+(wanted-old)*lo,True

    def frame(t):
        nonlocal peak_z, peak_clearance, touched_obstacle_corridor, did_clear, clearance_time, min_clearance
        lift=drive_envelope(t,s.lift_pulse_s)
        drive=drive_envelope(t,s.drive_pulse_s)
        gx=s.drive_gradient_t_m*drive
        gz=s.lift_gradient_t_m*lift
        G=gradient_tensor(m_eff,gx,gz)
        positions=initial_nodes+np.array([x,z])
        pts=sample_rel+np.array([x,z])
        zz=pts[:,1]; xx=pts[:,0]
        peak_z=max(peak_z,float(zz.max()))
        peak_clearance=max(peak_clearance,float(zz.min()-radius))
        overlap=(xx > x0-radius) & (xx < x1+radius)
        if bool(np.any(overlap)) and float(np.min(zz[overlap])) >= h+radius-1e-7:
            touched_obstacle_corridor=True
        if touched_obstacle_corridor and float(xx.min()) >= x1+radius-1e-7:
            if not did_clear:clearance_time=t
            did_clear=True
        if bool(np.any(overlap)):
            min_clearance=min(min_clearance,float(np.min(zz[overlap])-radius-h))
        # A linear field gradient, B=G*[x,z]; arrows are physical local field
        # directions, but no actual coil layout is claimed.
        sample_idx=np.linspace(0,len(positions)-1,5).astype(int)
        sample_pos=positions[sample_idx]
        Bs=(G @ sample_pos.T).T
        moment_dir=float(np.rad2deg(np.arctan2(m_eff[0],m_eff[1]))) if m_norm else 0.
        profile=[{'x':round(float(mid[0]*1000+x*1000),6),
                  'z':round(float(mid[1]*1000+z*1000),6),
                  'mx':round(float(m[0]/max(profile_norm,1e-30)),6),
                  'mz':round(float(m[1]/max(profile_norm,1e-30)),6)}
                 for mid,m in zip(mids0,moments)]
        return {
            't_s':round(t,5),'magnet_deg':round(moment_dir,4),
            'body_deg':0.0,'x_mm':round(x*1000,6),
            'z_mm':round((shape['center_z_m']+z)*1000,6),
            'end_to_end_mm':round(float(np.linalg.norm(positions[-1]-positions[0])*1000),6),
            'torque_n_m':0.0,'nodes_mm':np.round(positions*1000,6).tolist(),
            'field':[{'x':round(float(pt[0]*1e3),6),'y':0.,'z':round(float(pt[1]*1e3),6),
                      'bx':round(float(b[0]*1e3),8),'bz':round(float(b[1]*1e3),8),
                      'bmag':round(float(np.linalg.norm(b)*1e3),8)} for pt,b in zip(sample_pos,Bs)],
            'profile':profile,'lift_gradient_t_m':round(gz,4),
            'drive_gradient_t_m':round(gx,4),'force_x_uN':round(m_norm*gx*1e6,5),
            'force_z_uN':round(m_norm*gz*1e6,5),
            'contact':'obstacle top' if bool(np.any(overlap & (abs(zz-(h+radius))<2e-6)))
                       else 'floor' if abs(float(zz.min())-radius)<2e-6 else 'free',
        }

    frame_times=np.linspace(0.,duration,s.frame_count)
    frames=[frame(0.)]
    # Time stepping keeps the commanded field independent of solved trajectory.
    t=0.
    for target in frame_times[1:]:
        while t < target-1e-12:
            dt=min(s.dt_s,target-t)
            tg=t+.5*dt
            gx=s.drive_gradient_t_m*drive_envelope(tg,s.drive_pulse_s)
            gz=s.lift_gradient_t_m*drive_envelope(tg,s.lift_pulse_s)
            fx=m_norm*gx; fz=m_norm*gz
            on_floor=abs(float((sample_rel[:,1]+z).min())-radius)<2e-6
            pts=sample_rel+np.array([x,z]);overlap=((pts[:,0]>x0-radius)&(pts[:,0]<x1+radius))
            on_top=bool(np.any(overlap & (abs(pts[:,1]-(h+radius)) < 2e-6)))
            if (on_floor or on_top) and fz<mass*9.81:
                normal=mass*9.81-fz
                friction=s.friction_coefficient*normal
                if abs(vx)<.00005 and abs(fx)<=friction: fx=0.;vx=0.
                else: fx-=math.copysign(friction,vx if abs(vx)>.00005 else fx)
            # Implicit drag step, numerically stable for small inertia and strong drag.
            factor=1.0+dt*s.linear_drag_n_s_m/mass
            vx=(vx+dt*fx/mass)/factor
            vz=(vz+dt*(fz/mass-9.81))/factor
            dx=dt*vx;dz=dt*vz
            # Upward motion moves vertically first (rise before moving into wall).
            # Falling moves horizontally first (then land on top), with each
            # axis swept to the first contact; no teleport through the step.
            if dz>0:
                z,hit=sweep(z,z+dz,x,'z')
                if hit: vz=0.
                x,hit=sweep(x,x+dx,z,'x')
                if hit: vx=0.;wall_collisions+=1
            else:
                x,hit=sweep(x,x+dx,z,'x')
                if hit: vx=0.;wall_collisions+=1
                z,hit=sweep(z,z+dz,x,'z')
                if hit: vz=0.;top_collisions+=1
            if not allowed(x,z):
                raise RuntimeError('Obstacle collision post-condition failed')
            t+=dt
        frames.append(frame(float(target)))

    full_clear=did_clear
    # The crossing flag requires that at some point the body was *entirely*
    # beyond the obstacle, after occupying the obstacle corridor above its top.
    final_floor=abs(float((sample_rel[:,1]+z).min())-radius)<2e-6
    max_B=max((item['bmag'] for f in frames for item in f['field']), default=0.)
    return {
        'study':'obstacle',
        'model':'Step 4B — fixed-curvature rigid-sheet translation with idealized programmable magnetic field gradient',
        'mode':'SIMULATION-ONLY EXPLORATION · NOT SUPPLIED HARDWARE · NOT EXPERIMENTALLY CALIBRATED',
        'frames':frames,
        'geometry':{'length_mm':round(p.length_m*1e3,5),'width_mm':round(p.width_m*1e3,5),
                    'thickness_mm':round(p.thickness_m*1e3,5),
                    'obstacle_height_mm':round(h*1e3,5),
                    'obstacle_x0_mm':round(x0*1e3,5),'obstacle_x1_mm':round(x1*1e3,5),
                    'cube_side_mm':19.05},
        'results':{'travel_mm':round(float((x)*1e3),6),
                   'final_body_deg':0.,
                   'min_end_to_end_mm':round(float(np.linalg.norm(initial_nodes[-1]-initial_nodes[0])*1e3),6),
                   'max_end_to_end_mm':round(float(np.linalg.norm(initial_nodes[-1]-initial_nodes[0])*1e3),6),
                   'max_B_mT':round(max_B,6),'solve_s':0.,
                   'crossing':bool(full_clear),
                   'crossing_status':'Cleared the obstacle' if full_clear else 'Did not clear the obstacle',
                   'clearance_time_s':round(float(clearance_time),4) if clearance_time is not None else None,
                   'peak_height_mm':round(float(peak_z*1e3),5),
                   'peak_floor_clearance_mm':round(float(peak_clearance*1e3),5),
                   'wall_contacts':wall_collisions,'floor_or_top_contacts':top_collisions,
                   'effective_moment_uAm2':round(m_norm*1e6,6),
                   'max_magnetic_force_uN':round(m_norm*math.hypot(s.drive_gradient_t_m,s.lift_gradient_t_m)*1e6,6),
                   'weight_uN':round(mass*9.81*1e6,6),
                   'landed':bool(final_floor)},
        'limitations':[
            'HYPOTHETICAL programmable gradient: not generated by the provided single N52 magnet and three servos.',
            'Magnetic gradient is an externally commanded, curl-free/divergence-free local field, not a modeled coil.',
            'Shape and material-frame magnetization are frozen after an initial Step 2F equilibrium; no in-flight bending or body rotation.',
            'Collision is approximated by finite-radius sampled beads with swept-axis nonpenetration; no exact continuous beam contact.',
            'Inertial translation, linear drag, and approximate Coulomb friction are illustrative and uncalibrated.',
            'No self-contact, aerodynamic/hydrodynamic forces, precise dynamic field-coil realization, or motor feasibility.',
            'Numerical traversal is a conditional reduced-order result, NOT evidence of experimental obstacle traversal.'
        ],
    }
