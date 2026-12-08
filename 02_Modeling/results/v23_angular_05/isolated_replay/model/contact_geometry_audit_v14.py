"""v0.14 diagnostic: replay v0.13 and inspect nonadjacent centerline segments.
Does not certify finite-thickness self-contact or rolling dynamics.
Run from 02_Modeling: python3 model/contact_geometry_audit_v14.py
"""
from __future__ import annotations
import argparse
import csv
import sys
from pathlib import Path
import numpy as np
import multi_event_contact_v13 as v13


def cross(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


def segments_intersect(a, b, c, d, eps=1e-14):
    r = b - a
    s = d - c
    denom = cross(r, s)
    diff = c - a
    if abs(denom) > eps:
        t = cross(diff, s) / denom
        u = cross(diff, r) / denom
        return -1e-10 <= t <= 1 + 1e-10 and -1e-10 <= u <= 1 + 1e-10
    if abs(cross(diff, r)) > eps:
        return False
    return (max(min(a[0], b[0]), min(c[0], d[0])) <=
            min(max(a[0], b[0]), max(c[0], d[0])) + eps and
            max(min(a[1], b[1]), min(c[1], d[1])) <=
            min(max(a[1], b[1]), max(c[1], d[1])) + eps)


def point_segment_distance(p, a, b):
    ab = b - a
    t = float(np.dot(p - a, ab) / max(float(np.dot(ab, ab)), 1e-30))
    t = min(1.0, max(0.0, t))
    return float(np.linalg.norm(p - (a + t * ab)))


def closest_nonadjacent_segments(nodes):
    count = len(nodes) - 1
    best = (np.inf, -1, -1, False)
    for i in range(count):
        for j in range(i + 3, count):
            a, b, c, d = nodes[i], nodes[i + 1], nodes[j], nodes[j + 1]
            intersects = segments_intersect(a, b, c, d)
            dist = 0.0 if intersects else min(
                point_segment_distance(a, c, d),
                point_segment_distance(b, c, d),
                point_segment_distance(c, a, b),
                point_segment_distance(d, a, b),
            )
            if dist < best[0]:
                best = (dist, i, j, intersects)
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--end-deg', type=float, default=332.)
    parser.add_argument('--start-audit-deg', type=float, default=325.)
    parser.add_argument('--step-deg', type=float, default=1.)
    options = parser.parse_args()
    records = []
    original_evaluate = v13.evaluate

    def capture(*args, **kwargs):
        state = original_evaluate(*args, **kwargs)
        if state['angle'] >= options.start_audit_deg - 1e-9:
            dist, i, j, intersects = closest_nonadjacent_segments(state['nodes'])
            forces = state['cone']['forces']
            n0, t0 = forces.get(0, (0.0, 0.0))
            n12, t12 = forces.get(12, (0.0, 0.0))
            records.append({
                'angle_deg': state['angle'], 'anchor': state['anchor'],
                'closest_segment_a': i, 'closest_segment_b': j,
                'minimum_centerline_distance_um': dist * 1e6,
                'centerline_intersection': bool(intersects),
                'strip_thickness_um': float(args[0].thickness_m * 1e6),
                'below_thickness_screen': bool(dist < args[0].thickness_m),
                'endpoint_0_to_12_um': float(np.linalg.norm(state['nodes'][0] - state['nodes'][12]) * 1e6),
                'node_0_gap_um': float(state['gaps'][0]),
                'node_12_gap_um': float(state['gaps'][12]),
                'node_0_normal_uN': float(n0 * 1e6),
                'node_0_friction_ratio': float(abs(t0) / n0) if n0 > 0 else None,
                'node_12_normal_uN': float(n12 * 1e6),
                'node_12_friction_ratio': float(abs(t12) / n12) if n12 > 0 else None,
                'signed_residual': state['sres'], 'cone_residual': state['cone']['residual'],
            })
        return state

    v13.evaluate = capture
    # Let v0.13 use its normal CLI interface. It may stop at 331 degrees,
    # but capture() still observes that rejected candidate before the stop.
    old_argv = sys.argv
    sys.argv = [old_argv[0], '--end-deg', str(options.end_deg),
                '--step-deg', str(options.step_deg), '--print-every-deg', '10']
    try:
        v13.main()
    finally:
        sys.argv = old_argv
        v13.evaluate = original_evaluate

    out = Path(__file__).resolve().parent.parent / 'results' / 'v14_geometry_audit.csv'
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    print('\n=== v0.14 GEOMETRY / FRICTION AUDIT ===')
    print('Angle   Pair     separation(um)  intersect  below_thickness  end-to-end(um)  cone_residual')
    for r in records:
        if abs(r['angle_deg'] - round(r['angle_deg'])) < 1e-7:
            print(f"{r['angle_deg']:6.1f}  {r['closest_segment_a']:2d}-{r['closest_segment_b']:<2d}"
                  f"    {r['minimum_centerline_distance_um']:11.3f}  "
                  f"{str(r['centerline_intersection']):>9s}  "
                  f"{str(r['below_thickness_screen']):>15s}  "
                  f"{r['endpoint_0_to_12_um']:14.3f}  {r['cone_residual']:.3e}")
    print('SAVED:', out)
    print('NOTE: centerline separation < thickness is a screening flag, not a certified collision.')
    print('NOTE: v0.13 output CSVs are regenerated; archive them first if needed.')

if __name__ == '__main__':
    main()
