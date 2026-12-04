"""ME696: check measured above/side magnet geometry without changing the baseline solver.

Run (example offsets, NOT measurements):
 python -m simulator.models.experiment_geometry --x-mm -60 --z-mm 25 --pole N

Coordinates: sheet center=(0,0,0); x horizontal, z upward. Magnet center
(x_mm, 0, z_mm) is relative to the sheet. The caliper edge gap is NOT this.
Reports uncalibrated finite-N52 field and gradient, not robot deformation.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import numpy as np
from simulator.models.n52_inertial import cube_field_gradient, CUBE_SIDE_M, N52_BR_T
from simulator.models.literature_reference import HU_2018_LENGTH_M


def examine(x_mm: float, z_mm: float, pole: str = "N") -> dict:
    if pole not in ("N", "S"):
        raise ValueError("pole must be N or S")
    if not np.all(np.isfinite([x_mm, z_mm])):
        raise ValueError("offsets must be finite")
    # Sheet lies along x. Reject a center position that intersects the cube.
    L = HU_2018_LENGTH_M * 1000
    if abs(z_mm) <= CUBE_SIDE_M*500 and abs(x_mm) <= (CUBE_SIDE_M*500 + L/2):
        raise ValueError("magnet cube intersects sheet; use a noncontact geometry")

    # N up (+z) is 0 degrees, S up (-z) is 180 degrees.
    angle_deg = 0 if pole == "N" else 180
    x_positions_mm = [-L/2, 0.0, L/2]
    points = np.array([[x*1e-3, 0., 0.] for x in x_positions_mm])
    center = [x_mm*1e-3, 0., z_mm*1e-3]
    B, gradient = cube_field_gradient(points, center, angle_deg, N52_BR_T)
    samples = []
    for x, field, grad in zip(x_positions_mm, B, gradient):
        samples.append({
            "sheet_x_mm": round(float(x), 6),
            "B_xyz_mT": [round(float(v*1e3), 6) for v in field],
            "B_magnitude_mT": round(float(np.linalg.norm(field)*1e3), 6),
            "gradient_Bz_xyz_T_per_m": [round(float(v), 6) for v in grad[2]]
        })
    return {
        "model": "approximate finite 19.05-mm N52 cube external field, 4x4 face quadrature",
        "not_a_deformation_or_locomotion_prediction": True,
        "measured_offsets": False,
        "magnet_center_mm": {"x": x_mm, "y": 0.0, "z": z_mm},
        "north_or_south_facing_up": pole,
        "center_distance_mm": round(float(np.hypot(x_mm, z_mm)), 6),
        "assumed_Br_T": N52_BR_T,
        "samples": samples
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x-mm", type=float, default=-60., help="magnet-center horizontal offset (illustrative)")
    parser.add_argument("--z-mm", type=float, default=25., help="magnet-center height relative to sheet (illustrative)")
    parser.add_argument("--pole", choices=["N", "S"], default="N")
    parser.add_argument("--output", type=Path, default=None, help="optional JSON output file")
    args = parser.parse_args()
    report = examine(args.x_mm, args.z_mm, args.pole)
    result = json.dumps(report, indent=2)
    print(result)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(result + "\n")
