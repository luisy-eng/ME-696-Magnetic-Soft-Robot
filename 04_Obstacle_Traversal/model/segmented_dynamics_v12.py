#!/usr/bin/env python3
"""ME696 v1.2: 12 inextensible planar links with independent hinge bending.

VERIFICATION STAGE ONLY: no magnetic forces, jumping, obstacle traversal, or
force-certified frictional contact.  SI units internally.  Node 0 has free
translation. Each of N segment orientations is an independent generalized DOF.

q = [x_node0, z_node0, theta_0 ... theta_(N-1)];
xdot etc.  Mass matrix includes distributed link-center translational kinetic
energy and link rotational inertias.  Convective accelerations are analytic.
Bending energy = 1/2 (EI/l) sum (theta[i+1]-theta[i])**2.
"""
import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.linalg import solve


@dataclass(frozen=True)
class Parameters:
    n: int = 12
    length: float = 3.7e-3
    width: float = 1.5e-3
    thickness: float = 185e-6
    youngs_modulus: float = 84500.0  # assumed, NOT experimentally calibrated
    density: float = 1800.0         # assumed
    gravity: float = 9.80665
    kn: float = 200.0                # N/m, exploratory penalty law only
    cn: float = 0.003                # N*s/m, exploratory damping
    mu: float = 0.35                 # assumed; regularized dynamic friction
    slip_speed: float = 0.001        # m/s
    bending_damping: float = 0.0     # N*m*s/rad

    @property
    def link_length(self): return self.length / self.n
    @property
    def mass(self): return self.density * self.length * self.width * self.thickness
    @property
    def link_mass(self): return self.mass / self.n
    @property
    def second_moment(self): return self.width * self.thickness**3 / 12
    @property
    def EI(self): return self.youngs_modulus * self.second_moment
    @property
    def hinge_k(self): return self.EI / self.link_length
    @property
    def link_inertia(self): return self.link_mass * self.link_length**2 / 12
    @property
    def radius(self): return self.thickness / 2


class SegmentedStrip:
    def __init__(self, p=Parameters()):
        self.p = p
        self.nd = p.n + 2

    def configuration(self, q, v=None):
        """Return nodes, midpoint Jacobians, midpoint convective accelerations.

        J[k,:,a] = d(midpoint_k)/dq[a]; jdotv excludes qdd terms.
        """
        p = self.p
        q = np.asarray(q, dtype=float)
        if q.shape != (self.nd,):
            raise ValueError(f'q must have shape ({self.nd},)')
        theta = q[2:]
        e = np.stack((np.cos(theta), np.sin(theta)), axis=1)
        ep = np.stack((-np.sin(theta), np.cos(theta)), axis=1)
        n = p.n
        nodes = np.empty((n + 1, 2))
        nodes[0] = q[:2]
        nodes[1:] = q[:2] + p.link_length * np.cumsum(e, axis=0)
        centers = (nodes[:-1] + nodes[1:]) / 2
        # Lower-triangular link influence: full previous links, half current link
        w = np.tril(np.ones((n, n)), k=-1) + .5 * np.eye(n)
        j = np.zeros((n, 2, self.nd))
        j[:, 0, 0] = 1
        j[:, 1, 1] = 1
        j[:, :, 2:] = p.link_length * np.einsum('ij,jc->icj', w, ep)
        jdotv = np.zeros((n, 2))
        if v is not None:
            omega2 = np.asarray(v, dtype=float)[2:]**2
            jdotv = -p.link_length * (w @ (e * omega2[:, None]))
        return nodes, centers, j, jdotv

    def node_jacobians(self, q):
        th = np.asarray(q)[2:]
        ep = np.stack((-np.sin(th), np.cos(th)), axis=1)
        w = np.tril(np.ones((self.p.n + 1, self.p.n)), k=-1)
        j = np.zeros((self.p.n + 1, 2, self.nd))
        j[:, 0, 0] = 1
        j[:, 1, 1] = 1
        j[:, :, 2:] = self.p.link_length * np.einsum('ij,jc->icj', w, ep)
        return j

    def mass_matrix(self, q):
        _, _, j, _ = self.configuration(q)
        m = self.p.link_mass * np.einsum('kci,kcj->ij', j, j)
        m[2:, 2:] += self.p.link_inertia * np.eye(self.p.n)
        return .5 * (m + m.T)

    def bending_energy(self, q):
        return .5 * self.p.hinge_k * float(np.sum(np.diff(q[2:])**2))

    def bending_gradient(self, q):
        th = q[2:]
        d = np.diff(th)
        out = np.zeros(self.nd)
        out[2:-1] -= self.p.hinge_k * d
        out[3:] += self.p.hinge_k * d
        return out

    def potential(self, q, gravity=True):
        _, centers, _, _ = self.configuration(q)
        return self.bending_energy(q) + (self.p.link_mass * self.p.gravity * np.sum(centers[:, 1]) if gravity else 0)

    def kinetic_energy(self, q, v):
        return .5 * float(v @ (self.mass_matrix(q) @ v))

    def floor_forces(self, q, v):
        """Sampled node/segment-midpoint centerline circle-contact proxy.

        Returns generalized forces, total vertical reaction and max penetration.
        Contact is one-sided Kelvin-Voigt with regularized velocity friction.
        Node/midpoint sampling does not certify continuous finite-thickness contact.
        """
        p = self.p
        nodes, centers, jc, _ = self.configuration(q)
        jn = self.node_jacobians(q)
        pts = np.concatenate((nodes, centers), axis=0)
        jac = np.concatenate((jn, jc), axis=0)
        # weighted samples: total force response corresponds to sum of contacts;
        # stiffness is phenomenological and mesh-dependent, not fitted.
        generalized = np.zeros(self.nd)
        reaction = 0.0
        max_depth = 0.0
        for point, js in zip(pts, jac):
            depth = p.radius - point[1]
            if depth <= 0:
                continue
            velocity = js @ v
            N = max(0.0, p.kn * depth - p.cn * velocity[1])
            F = np.array([-p.mu * N * np.tanh(velocity[0] / p.slip_speed), N])
            generalized += js.T @ F
            reaction += N
            max_depth = max(max_depth, float(depth))
        return generalized, reaction, max_depth

    def acceleration(self, q, v, gravity=True, contact=False):
        p = self.p
        _, _, jc, jdotv = self.configuration(q, v)
        M = p.link_mass * np.einsum('kci,kcj->ij', jc, jc)
        M[2:, 2:] += p.link_inertia * np.eye(p.n)
        f = -p.link_mass * np.einsum('kci,kc->i', jc, jdotv)
        f -= self.bending_gradient(q)
        if gravity:
            f -= p.link_mass * p.gravity * np.sum(jc[:, 1, :], axis=0)
        if p.bending_damping:
            omega_diff = np.diff(v[2:])
            tmp = np.zeros(self.nd)
            tmp[2:-1] -= p.bending_damping * omega_diff
            tmp[3:] += p.bending_damping * omega_diff
            f -= tmp
        if contact:
            fc, _, _ = self.floor_forces(q, v)
            f += fc
        return solve(M, f, assume_a='pos', check_finite=False)

    def rhs(self, state, gravity=True, contact=False):
        q, v = np.split(np.asarray(state), 2)
        return np.concatenate((v, self.acceleration(q, v, gravity=gravity, contact=contact)))

    def rk4(self, state, dt, gravity=True, contact=False):
        k1 = self.rhs(state, gravity, contact)
        k2 = self.rhs(state + .5 * dt * k1, gravity, contact)
        k3 = self.rhs(state + .5 * dt * k2, gravity, contact)
        k4 = self.rhs(state + dt * k3, gravity, contact)
        return state + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4)

    def initially_straight(self, z0=None):
        q = np.zeros(self.nd)
        q[1] = self.p.radius if z0 is None else z0
        return q


def demo(out, figure, dt=2e-6, duration=.001):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out, figure = Path(out), Path(figure)
    out.mkdir(parents=True, exist_ok=True)
    figure.mkdir(parents=True, exist_ok=True)
    model = SegmentedStrip()
    p = model.p
    q = model.initially_straight(.001)
    q[2:] = np.linspace(-.3, .3, p.n)  # a deliberate bent initial shape
    v = np.zeros(model.nd)
    state = np.r_[q, v]
    E0 = model.kinetic_energy(q, v) + model.potential(q, gravity=False)
    rows, paths = [], []
    count = round(duration / dt)
    for k in range(count + 1):
        if k % max(1, count // 100) == 0 or k == count:
            qt, vt = np.split(state, 2)
            nodes, _, _, _ = model.configuration(qt)
            Et = model.kinetic_energy(qt, vt) + model.potential(qt, gravity=False)
            rows.append([k*dt, Et, (Et-E0)/max(abs(E0),1e-30), model.bending_energy(qt)])
            if len(paths) < 6 and k % max(1, count // 5) == 0:
                paths.append((k*dt, nodes.copy()))
        if k < count:
            state = model.rk4(state, dt, gravity=False, contact=False)
            if not np.all(np.isfinite(state)):
                raise RuntimeError('Nonfinite dynamics: reduce the timestep')
    with (out / 'v12_energy_trace.csv').open('w', newline='') as f:
        writer=csv.writer(f);writer.writerow(['time_s','total_energy_J','relative_energy_error','bending_energy_J']);writer.writerows(rows)
    fig, axes=plt.subplots(1,2,figsize=(11,4))
    for t,nodes in paths:
        axes[0].plot(nodes[:,0]*1e3,nodes[:,1]*1e3,'o-',ms=2,label=f'{t*1e3:.2f} ms')
    axes[0].axis('equal');axes[0].set_xlabel('x [mm]');axes[0].set_ylabel('z [mm]');axes[0].legend(fontsize=7)
    axes[0].set_title('Free-space undamped bending (no magnet)')
    axes[1].plot([r[0]*1e3 for r in rows],[r[2] for r in rows]); axes[1].axhline(0,color='gray',lw=.7)
    axes[1].set_xlabel('time [ms]');axes[1].set_ylabel('relative energy error')
    axes[1].set_title('Total mechanical energy drift')
    fig.tight_layout();fig.savefig(figure/'v12_bending_verification.png',dpi=160);plt.close(fig)
    info={'version':'1.2','model':'12-link inextensible dynamic verification, no magnetic actuation','n_links':p.n,'n_nodes':p.n+1,'degrees_of_freedom':model.nd,'initial_energy_J':E0,'max_abs_relative_energy_error':max(abs(r[2]) for r in rows),'duration_s':duration,'dt_s':dt,'mass_kg':p.mass,'EI_Nm2':p.EI,'hinge_stiffness_Nm_per_rad':p.hinge_k,'obstacle_traversal_demonstrated':False,'jump_demonstrated':False,'parameters_assumed_not_measured':['youngs_modulus','density','contact_stiffness','contact_damping','friction']}
    (out/'v12_summary.json').write_text(json.dumps(info,indent=2)+'\n')
    print(json.dumps(info,indent=2))
    return info


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',default='04_Obstacle_Traversal/results/v12_verify')
    parser.add_argument('--figures',default='04_Obstacle_Traversal/figures/v12_verify')
    parser.add_argument('--dt',type=float,default=2e-6)
    parser.add_argument('--duration',type=float,default=.001)
    opts=parser.parse_args()
    demo(opts.out,opts.figures,opts.dt,opts.duration)
