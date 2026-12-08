"""ME696 v0.3: independent diagnostic for floor and self-contact geometry.

Read-only with respect to simulator source code. Uses the expanded multistart
search for the free-translation dipole equilibrium. Reports geometric checks;
does not add self-contact forces to the equilibrium solver.
"""
from pathlib import Path
import csv
import numpy as np
from magnetic_strip import Parameters
from free_translation_strip import SearchSettings, optimize_translation


def cross(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


def segment_distance(a, b, c, d):
    """Exact minimum distance between two closed 2D line segments."""
    r, s = b - a, d - c
    denom = cross(r, s)
    if abs(denom) > 1e-18:
        t = cross(c - a, s) / denom
        u = cross(c - a, r) / denom
        if 0 <= t <= 1 and 0 <= u <= 1:
            return 0.0  # centerline crossing

    def point_to_segment_distance(p, v, w):
        vec = w - v
        lsq = float(np.dot(vec, vec))
        t = 0.0 if lsq == 0 else float(np.clip(np.dot(p - v, vec) / lsq, 0, 1))
        return float(np.linalg.norm(p - (v + t * vec)))

    return min(point_to_segment_distance(a, c, d),
               point_to_segment_distance(b, c, d),
               point_to_segment_distance(c, a, b),
               point_to_segment_distance(d, a, b))


def main():
    p = Parameters(segments=32)
    settings = SearchSettings(x_seeds_mm=(-2., 0., 2.),
                              theta_seeds_rad=(-1.4, -0.7, 0., 0.7, 1.4),
                              maxiter=1200)
    sol = optimize_translation(p, 'dipole', settings=settings)
    nodes = np.asarray(sol['nodes_m'], dtype=float)
    thickness = p.thickness_m
    n = len(nodes) - 1
    ds = p.length_m / n

    if nodes.shape != (n + 1, 2) or not np.all(np.isfinite(nodes)):
        raise RuntimeError('Invalid/nonfinite strip geometry')

    lengths = np.linalg.norm(np.diff(nodes, axis=0), axis=1)
    max_length_error = float(np.max(np.abs(lengths - ds)))
    min_centerline_z = float(np.min(nodes[:, 1]))

    # Straight segment lower envelope for rectangular thickness t, normal
    # to each segment. Endpoint values suffice since boundaries are linear.
    min_material_z = float('inf')
    for i in range(n):
        v = nodes[i+1] - nodes[i]
        normal_z = abs(v[0]) / np.linalg.norm(v)
        min_material_z = min(min_material_z,
            min(nodes[i, 1], nodes[i+1, 1]) - (thickness/2) * normal_z)

    pairs = []
    for i in range(n):
        for j in range(i + 2, n):  # Adjacent segments intentionally excluded
            distance = segment_distance(nodes[i], nodes[i+1], nodes[j], nodes[j+1])
            if distance <= 1e-9:
                classification = 'CENTERLINE_CROSSING'
            elif distance < thickness - 1e-9:
                classification = 'POSSIBLE_THICKNESS_OVERLAP'
            else:
                classification = 'CLEAR'
            pairs.append((i, j, distance, classification))

    pairs.sort(key=lambda x: x[2])
    crossings = [r for r in pairs if r[3] == 'CENTERLINE_CROSSING']
    potential = [r for r in pairs if r[3] == 'POSSIBLE_THICKNESS_OVERLAP']
    out = Path(__file__).resolve().parent.parent / 'results'
    out.mkdir(parents=True, exist_ok=True)
    path = out / 'v03_geometry_contact_diagnostics.csv'
    with path.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['segment_i_zero_based','segment_j_zero_based',
                         'centerline_min_distance_mm','classification'])
        for i, j, distance, classification in pairs:
            writer.writerow([i, j, f'{1000*distance:.8f}', classification])

    print(f'Solver success: {sol["success"]}; boundary hit: {sol["boundary_hit"]}')
    print(f'Free equilibrium x: {sol["x_mm"]:.5f} mm; E: {sol["energy_j"]:.8e} J')
    print(f'Max link-length error: {max_length_error*1e6:.4f} um')
    print(f'Min centerline height: {min_centerline_z*1e3:.5f} mm')
    print(f'Min finite-thickness material height above floor: {min_material_z*1e3:.5f} mm')
    print(f'Nonadjacent centerline crossings: {len(crossings)}')
    print(f'Nonadjacent pairs closer than thickness ({thickness*1e3:.3f} mm): {len(potential)}')
    if pairs:
        print(f'Closest nonadjacent pair: {pairs[0][0]}, {pairs[0][1]}; distance {pairs[0][2]*1e3:.5f} mm')
    for i, j, d, classification in (crossings + potential)[:12]:
        print(f'  WARNING: segments {i} and {j}: {d*1e3:.5f} mm {classification}')
    print('NOTE: Proximity to nonadjacent segments flags possible ribbon overlap,')
    print('      but exact finite-width contact requires a more complete geometry model.')
    print('NOTE: This checks one solved shape, not all possible equilibria or dynamics.')
    print('SAVED:', path)


if __name__ == '__main__':
    main()
