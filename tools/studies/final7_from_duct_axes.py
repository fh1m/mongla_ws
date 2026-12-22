#!/usr/bin/env python3
"""The seven action lines of the shell hull from its bores' own cylinders.

The planned shell hull (Onshape Assembly 2) is not the hull that flies:
`hull_geometry.yaml` and the firmware's frame 4 describe the flown one, and
the control bench holds the two together. This reads the shell hull's seven
bores (Onshape `bodydetails`, cylinders of radius 39.4 mm) and writes the
allocation it would fly with, so the change can be judged before the board's
frame is rebuilt for it (measured-bars §136). It also cross-checks the hubs
`step_to_glb.py --dump --thrusters` reads off the propellers: a hub on the
wrong part or an axis swapped puts a hub off its bore.

The algebra is numpy only, never `arati_control.geometric_allocation`, so the
result stays a second reading rather than a copy of that module.

    python3 tools/studies/final7_from_duct_axes.py duct_axes.json \
        -o ~/arati_data/cad/2026-12-22-assembly2-final/final7_shell_geometry.json

Input: {"source": ..., "sha256": ..., "ducts": [{"name", "role", "point_mm",
"axis"}]} in the STEP axes, millimetres, about any origin. Never write the
output over `test/data/final7_geometry.json`: that is the flown hull.
"""
import argparse
import json
from pathlib import Path

import numpy as np

ORDER = ('axial', 'vertical_a', 'vertical_b', 'lateral_a', 'lateral_b', 'roll_a', 'roll_b')
SCALE_M = 0.25        # moments divided by this before the SVD, as in the first reading


def columns(lines):
    b = []
    for p, a in lines:
        b.append(list(a) + list(np.cross(p, a)))
    return np.asarray(b).T


def scaled_sv(b):
    s = b.copy()
    s[3:] /= SCALE_M
    return np.linalg.svd(s, compute_uv=False)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('ducts', type=Path)
    ap.add_argument('-o', '--out', type=Path, required=True)
    a = ap.parse_args(argv)
    src = json.loads(a.ducts.read_text())
    by_role = {d['role']: d for d in src['ducts']}
    pts = np.asarray([by_role[r]['point_mm'] for r in ORDER], float)
    datum = pts.mean(0)
    rows, lines = [], []
    for r in ORDER:
        d = by_role[r]
        ax = np.asarray(d['axis'], float)
        ax = ax / np.linalg.norm(ax)
        ax = ax * np.sign(ax[np.argmax(np.abs(ax))])          # CAD-positive, as the first reading
        p = np.asarray(d['point_mm'], float) - datum
        p = p - np.dot(p, ax) * ax                             # the line's point nearest the datum
        lines.append((p / 1000.0, ax))
        rows.append({'motor_instance': r, 'duct_instance': d['name'],
                     'positive_sign': 'arbitrary CAD-positive force',
                     'axis_point_nearest_datum_mm': (p + datum).tolist(),
                     'lever_arm_from_datum_m': (p / 1000.0).tolist(),
                     'unit_direction_cad': ax.tolist()})
    b = columns(lines)
    for row, col in zip(rows, b.T):
        row['allocation_column'] = col.tolist()
    _, s, vt = np.linalg.svd(b)
    rank = int((s > 1e-9 * s[0]).sum())
    failures = []
    for i, r in enumerate(ORDER):
        bi = np.delete(b, i, axis=1)
        sv = scaled_sv(bi)
        failures.append({'removed_motor_instance': r,
                         'rank': int((np.linalg.svd(bi, compute_uv=False) > 1e-9 * s[0]).sum()),
                         'scaled_singular_values': sv.tolist()})
    p = {r: np.asarray(x['axis_point_nearest_datum_mm']) for r, x in zip(ORDER, rows)}
    sv = scaled_sv(b)
    out = {
        'input_sha256': src['sha256'],
        'source': src['source'],
        'frame': 'STEP axes: z long (stern at +z), y up, x across; right-handed',
        'datum_definition': 'mean of the seven bore-cylinder origins; construction datum only, NOT CG or CB',
        'datum_origin_mm': datum.tolist(),
        'thrusters': rows,
        'wrench_order': ['Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz'],
        'force_column_order': list(ORDER),
        'B_cad_SI': b.tolist(),
        'rank': rank,
        'nullspace': vt[rank:].T.tolist(),
        'condition_scaling_length_m': SCALE_M,
        'scaled_singular_values': sv.tolist(),
        'scaled_condition_number': float(sv[0] / sv[-1]),
        'single_thruster_failures': failures,
        'distances_mm': {
            'roll_pair_spacing_x_mm': float(p['roll_b'][0] - p['roll_a'][0]),
            'roll_pair_delta_z_mm': float(p['roll_b'][2] - p['roll_a'][2]),
            'vertical_pair_spacing_z_mm': float(p['vertical_a'][2] - p['vertical_b'][2]),
            'lateral_pair_spacing_z_mm': float(p['lateral_a'][2] - p['lateral_b'][2]),
            'lateral_pair_offset_from_hull_axis_y_mm': float((p['lateral_a'][1] + p['lateral_b'][1]) / 2
                                                             - p['axial'][1]),
        },
        'limitations': [
            'Bore axes, not propeller hubs: the two differ by the stacks\' coaxiality (0.03-0.08 mm).',
            'No propeller reaction torque, thrust bounds, CG, CB or hydrodynamics; geometry only.',
            'Rank does not certify closed-loop stability or thrust feasibility on the built vehicle.',
        ],
    }
    a.out.write_text(json.dumps(out, indent=2) + '\n')
    print(f'rank {rank}, scaled condition {out["scaled_condition_number"]:.4f} -> {a.out}')


if __name__ == '__main__':
    main()
