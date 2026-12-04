"""ME696 Step 4A / offline browser GUI backed by the original Step 2F Python solver.

The server listens ONLY on localhost by default. It is not a public hosting service.
CLI: python -m web3d.server
"""
from __future__ import annotations

import argparse
import os
import mimetypes
from urllib.parse import urlsplit, unquote
import json
import math
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
import sys
import time
import traceback
import webbrowser

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simulator.models.deformation import SheetParameters, magnetization_moments
from simulator.models.coupled_rolling import CoupledSettings, simulate_coupled_rolling
from simulator.models.magnetic_field import DEFAULT_BR_T, SIDE_M, dipole_field, magnet_moment
from simulator.models.obstacle_exploration import solve_obstacle_study
from simulator.models.soft_obstacle import solve_flexible_study
from simulator.models.n52_inertial import solve_n52_inertial
from simulator.models.literature_reference import (
    HU_2018_LENGTH_M, HU_2018_WIDTH_M, HU_2018_THICKNESS_M,
    parameter_provenance,
)

WEB = Path(__file__).resolve().parent
SITE = ROOT / "site"

DEFAULTS = {
    'distance_mm': 60.0,
    'magnet_x_mm': 0.0,
    'magnet_z_mm': -60.0,
    'magnet_initial_deg': 0.0,
    'br_t': 1.43,
    'turn_deg': 360.0,
    'duration_s': 8.0,
    'modulus_kpa': 100.0,
    'magnetization_ka_m': 60.0,
    'phase_deg': 0.0,
    'thickness_mm': HU_2018_THICKNESS_M * 1e3,
    'obstacle_ratio': 10.0,
    'n_steps': 41,
    'study_mode': 'flat',
    'lift_gradient_t_m': 4.5,
    'drive_gradient_t_m': 1.4,
    'bend_field_mt': 4.0,
    'integration_dt_s': 0.001,
}

# Numerical validity guardrails; these are UI exploration bounds, not hardware limits.
BOUNDS = {
    'distance_mm': (60.0, 130.0),
    'magnet_x_mm': (-130.0, 130.0),
    'magnet_z_mm': (-130.0, 130.0),
    'magnet_initial_deg': (0.0, 180.0),
    'br_t': (1.42, 1.48),
    'turn_deg': (-720.0, 720.0),
    'duration_s': (2.0, 30.0),
    'modulus_kpa': (30.0, 500.0),
    'magnetization_ka_m': (0.0, 150.0),
    'phase_deg': (-180.0, 180.0),
    'thickness_mm': (0.10, 0.35),
    'obstacle_ratio': (10.0, 30.0),
    'n_steps': (11, 101),
    'lift_gradient_t_m': (0.0, 8.0),
    'drive_gradient_t_m': (0.0, 4.0),
    'bend_field_mt': (0.0, 12.0),
    'integration_dt_s': (0.0002, 0.003),
}


def read_parameters(obj):
    if not isinstance(obj, dict):
        raise ValueError('Parameters must be a JSON object')
    d = dict(DEFAULTS)
    if 'study_mode' in obj:
        if obj['study_mode'] not in ('flat','obstacle','soft_obstacle','physical_obstacle','physical_flat'):
            raise ValueError('study_mode must be flat, obstacle, soft_obstacle, physical_obstacle or physical_flat')
        d['study_mode'] = obj['study_mode']
    for name, (lo, hi) in BOUNDS.items():
        if name in obj:
            try:
                number = float(obj[name])
            except (TypeError, ValueError) as exc:
                raise ValueError(f'{name} must be a number') from exc
            if not math.isfinite(number) or not lo <= number <= hi:
                raise ValueError(f'{name} must be in [{lo}, {hi}]')
            d[name] = int(round(number)) if name == 'n_steps' else number
    # Keep the legacy reference model's magnet below the floor at -distance
    # unless a signed magnet height is explicitly supplied.
    if 'magnet_z_mm' not in obj:
        d['magnet_z_mm'] = -d['distance_mm']
    return d


def calculate(raw=None):
    """Compute Step2F poses and physical field arrows; no prescribed robot animation."""
    v = read_parameters(raw or {})
    p = SheetParameters(
        n_segments=16,
        length_m=HU_2018_LENGTH_M, width_m=HU_2018_WIDTH_M,
        thickness_m=v['thickness_mm'] * 1e-3,
        youngs_modulus_pa=v['modulus_kpa'] * 1e3,
        magnetization_a_per_m=v['magnetization_ka_m'] * 1e3,
        profile_phase_deg=v['phase_deg'],
    )
    settings = CoupledSettings(
        magnet_distance_mm=v['distance_mm'],
        magnet_turn_deg=v['turn_deg'],
        duration_s=v['duration_s'],
        n_steps=v['n_steps'],
        solver_maxiter=120,
    )
    if v['study_mode'] in ('obstacle','soft_obstacle','physical_obstacle','physical_flat'):
        start = time.perf_counter()
        output = (solve_obstacle_study(p, v) if v['study_mode']=='obstacle' else
                  solve_flexible_study(p,v) if v['study_mode']=='soft_obstacle' else solve_n52_inertial(v))
        output['settings'] = v
        output['parameter_provenance'] = parameter_provenance(v)
        output['results']['solve_s'] = round(time.perf_counter() - start,3)
        return output
    start = time.perf_counter()
    result = simulate_coupled_rolling(p, settings)
    solve_seconds = round(time.perf_counter() - start, 3)

    # Magnetic field directions sampled at 5 positions near the sheet center.
    # The cube is outside the robot close-up, but affects all predictions.
    field_rows = []
    profile_rows = []
    field_max_mT = 0.0
    source = np.array([0., 0., -v['distance_mm'] * 1e-3])
    for i, angle in enumerate(result['magnet_angle_deg']):
        pose = result['poses_xz_m'][i]
        samples = pose[np.linspace(0, len(pose)-1, 5).astype(int)]
        positions = np.column_stack([samples[:, 0], np.zeros(len(samples)), samples[:, 1] + .001])
        vecs = dipole_field(positions, source,
                            magnet_moment(float(angle), DEFAULT_BR_T))
        field_max_mT = max(field_max_mT, float(np.linalg.norm(vecs, axis=1).max()*1e3))
        field_rows.append([{
            'x': round(float(pt[0]*1e3), 5),
            'y': 0.,
            'z': round(float(pt[2]*1e3), 5),
            'bx': round(float(b[0]*1e3), 7),
            'bz': round(float(b[2]*1e3), 7),
            'bmag': round(float(np.linalg.norm(b)*1e3), 7),
        } for pt, b in zip(positions, vecs)])

        q = result['joints_rad'][i]
        theta = np.r_[0., np.cumsum(q)]
        theta = theta - theta.mean() + np.deg2rad(result['body_angle_deg'][i])
        mids = (pose[1:] + pose[:-1]) * .5
        mom = magnetization_moments(theta, p)
        mom /= max(float(np.linalg.norm(mom, axis=1).max()), 1e-30)
        profile_rows.append([{
            'x': round(float(mid[0]*1e3), 5),
            'z': round(float(mid[1]*1e3), 5),
            'mx': round(float(mm[0]), 6),
            'mz': round(float(mm[2]), 6),
        } for mid, mm in zip(mids, mom)])

    frames = []
    for i in range(len(result['time_s'])):
        frames.append({
            't_s': round(float(result['time_s'][i]), 4),
            'magnet_deg': round(float(result['magnet_angle_deg'][i]), 4),
            'body_deg': round(float(result['body_angle_deg'][i]), 5),
            'x_mm': round(float(result['center_x_mm'][i]), 6),
            'z_mm': round(float(result['center_z_mm'][i]), 6),
            'end_to_end_mm': round(float(result['end_to_end_mm'][i]), 6),
            'torque_n_m': float(result['generalized_torque_n_m'][i]),
            'nodes_mm': np.round(result['poses_xz_m'][i] * 1e3, 6).tolist(),
            'field': field_rows[i],
            'profile': profile_rows[i],
        })
    return {
        'study': 'flat',
        'model': 'Step 2F — coupled quasi-static 16-link planar model',
        'mode': 'NUMERICAL PREDICTION — NOT EXPERIMENTAL',
        'settings': v,
        'parameter_provenance':parameter_provenance(v),
        'geometry': {'length_mm': HU_2018_LENGTH_M * 1e3, 'width_mm': HU_2018_WIDTH_M * 1e3,
                     'thickness_mm': v['thickness_mm'],
                     'cube_side_mm': round(SIDE_M * 1e3, 2),
                     'obstacle_height_mm': round(v['obstacle_ratio'] * v['thickness_mm'], 5),
                     'obstacle_x0_mm':3.1,'obstacle_x1_mm':4.45},
        'results': {
            'travel_mm': round(float(result['travel_mm']), 6),
            'final_body_deg': round(float(result['body_angle_deg'][-1]), 6),
            'min_end_to_end_mm': round(float(result['end_to_end_mm'].min()), 6),
            'max_end_to_end_mm': round(float(result['end_to_end_mm'].max()), 6),
            'max_B_mT': round(field_max_mT, 5),
            'solve_s': solve_seconds,
        },
        'limitations': [
            'Reference geometry is from Hu et al. (2018), Fig. 1a; supplied sample not measured. Material properties remain uncalibrated.',
            'N52 cube approximated by far-field point dipole.',
            'Floor placed at lowest mesh node, with no friction/slip or collisions.',
            'Rigid-roll-only translation omits deformation-driven contact motion.',
            'Obstacle drawn for reference only; motion is NOT obstacle collision-solved.',
            'No external experimental validation or calibration yet.',
        ],
        'frames': frames,
    }


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        print('[ME696 Web3D] ' + fmt % args)

    def send_bytes(self, code, data, mime):
        self.send_response(code)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store' if mime.startswith('application/json') else 'public, max-age=3600')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, code, obj):
        data = json.dumps(obj, separators=(',', ':'), allow_nan=False).encode()
        self.send_bytes(code, data, 'application/json; charset=utf-8')

    def do_GET(self):
        path = unquote(urlsplit(self.path).path)
        if path in ('/', '/index.html'):
            self.send_bytes(200, (SITE/'index.html').read_bytes(), 'text/html; charset=utf-8')
        elif path in ('/simulator', '/simulator/'):
            self.send_bytes(200, (WEB/'index.html').read_bytes(), 'text/html; charset=utf-8')
        elif path == '/plotly.min.js':
            self.send_bytes(200, (WEB/'plotly.min.js').read_bytes(), 'application/javascript; charset=utf-8')
        elif path == '/api/health':
            self.send_json(200, {'status':'ok','model':'Step 2F / 4B / 4C / 4D','defaults':DEFAULTS})
        elif path.startswith('/site/'):
            # Strictly serve assets under the website directory. No directory traversal.
            rel = path.removeprefix('/site/')
            requested = (SITE/rel).resolve()
            if not requested.is_relative_to(SITE.resolve()) or not requested.is_file():
                self.send_json(404, {'error':'File not found'})
                return
            mime, _ = mimetypes.guess_type(str(requested))
            self.send_bytes(200, requested.read_bytes(), mime or 'application/octet-stream')
        else:
            self.send_json(404, {'error':'Not found'})

    def do_POST(self):
        if self.path != '/api/simulate':
            return self.send_json(404, {'error':'Not found'})
        length = int(self.headers.get('Content-Length', '0'))
        if length < 1 or length > 8192:
            return self.send_json(413, {'error':'Invalid request length'})
        try:
            params = json.loads(self.rfile.read(length))
            self.send_json(200, calculate(params))
        except (ValueError, TypeError) as exc:
            self.send_json(400, {'error':str(exc)})
        except Exception as exc:
            traceback.print_exc()
            self.send_json(500, {'error': f'Numerical solver failed: {type(exc).__name__}: {exc}'})


def main():
    parser = argparse.ArgumentParser(description='ME696 Step4A interactive 3D simulator')
    parser.add_argument('--port', type=int, default=int(os.environ.get('PORT', '8765')))
    parser.add_argument('--host', default=os.environ.get('HOST', '127.0.0.1'))
    parser.add_argument('--no-browser', action='store_true')
    args = parser.parse_args()
    address = (args.host, args.port)
    with ThreadingHTTPServer(address, Handler) as httpd:
        url = f'http://127.0.0.1:{args.port}'
        print(f'\nME696 Project Website: {url}\nFull simulator: {url}/simulator\nStop: Ctrl+C\n')
        if not args.no_browser and args.host in ('127.0.0.1','localhost'):
            webbrowser.open(url)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print('\nStopping simulator.')

if __name__ == '__main__':
    main()
