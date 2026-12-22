#!/usr/bin/env python3
"""Draw the hull's port, plan and stern elevations from the STEP, as SVG.

    PYTHONNOUSERSITE=1 env -u PYTHONPATH ~/.venvs/cad/bin/python -I \\
        tools/site/hull_elevations.py Arati.step [-o docs/assets/diagrams/hull-elevations.svg]

    # an Onshape REST STEP, which names every product '0' and is in Onshape's
    # axes: names and the frame come from the same assembly's onshape_dump.js
    ... hull_elevations.py rest.step --dump hull.dump --origin-mm X Y Z

A real drawing, not a trace of a picture: OpenCascade's exact hidden-line
removal (HLRBRep) projects every solid of the assembly and keeps the edges a
viewer would see -- sharp edges, smooth-surface seams and silhouettes -- as
curves, discretised only at the end to a deflection far below a pixel. The
venv and the reader are `step_to_glb.py`'s.

Frame: the STEP's, about the hull-axis origin in `hull_geometry.yaml` (z the
long axis with the axial unit at +z, y up, x across). The axial unit is a
pusher at the stern, so the bow is -z and starboard +x (`hull_geometry.yaml`
`frame`). Views, as an observer stands:
    port       from -x, stern (+z) to the right, up is +y
    plan       from above, stern to the right, starboard (+x) at the top
    stern      from astern, looking forward; starboard (+x) on the right
Thrusters (each A2212 motor and its propeller) are drawn in the accent
colour; smooth seams are drawn lighter than sharp edges. The dimensions are
the STEP's exact envelope, from `hull_geometry.yaml`.
"""
import argparse
import sys
from pathlib import Path

import yaml
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.TopAbs import TopAbs_EDGE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_to_glb  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
GEOMETRY = REPO / 'src' / 'arati_control' / 'config' / 'hull_geometry.yaml'
DEFAULT_OUT = REPO / 'docs' / 'assets' / 'diagrams' / 'hull-elevations.svg'
SCALE = 1.3                     # SVG px per mm
DEFLECTION_MM = 0.02            # curve discretisation, about a fortieth of a pixel
INK, SEAM, ACCENT = '#2a5bd7', '#1b3a7a', '#004eff'

# view -> (normal toward the observer, image x direction)
VIEWS = {'port': ((-1, 0, 0), (0, 0, 1)),
         'plan': ((0, 1, 0), (0, 0, 1)),
         'stern': ((0, 0, 1), (1, 0, 0))}


def _polylines(shape):
    """Every edge of a projected compound as a list of (x, y) in mm."""
    out = []
    if shape is None or shape.IsNull():
        return out
    ex = TopExp_Explorer(shape, TopAbs_EDGE)
    while ex.More():
        e = TopoDS.Edge_s(ex.Current())
        ex.Next()
        d = GCPnts_QuasiUniformDeflection(BRepAdaptor_Curve(e), DEFLECTION_MM)
        if not d.IsDone() or d.NbPoints() < 2:
            continue
        out.append([(d.Value(i).X(), d.Value(i).Y()) for i in range(1, d.NbPoints() + 1)])
    return out


def project(groups, origin, view):
    """{group: {'sharp': [...], 'seam': [...]}}: the visible edges in one view."""
    n, vx = VIEWS[view]
    algo = HLRBRep_Algo()
    # One solid per Add. A compound of the whole hull came back with no
    # visible edges at all in two of the three views, silently.
    for key in groups:
        for shape in groups[key]:
            algo.Add(shape)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(*origin), gp_Dir(*n), gp_Dir(*vx))))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)
    out = {}
    for key in groups:
        sharp, seam = [], []
        for shape in groups[key]:
            sharp += _polylines(h.VCompound(shape)) + _polylines(h.OutLineVCompound(shape))
            seam += _polylines(h.Rg1LineVCompound(shape))
        out[key] = {'sharp': sharp, 'seam': seam}
    return out


def svg(views, envelope_mm) -> str:
    across, up, long_ = envelope_mm
    m, gap = 64.0, 76.0
    boxes = {}
    for view, groups in views.items():
        pts = [p for g in groups.values() for k in g.values() for line in k for p in line]
        boxes[view] = (min(p[0] for p in pts), min(p[1] for p in pts),
                       max(p[0] for p in pts), max(p[1] for p in pts))
    width = max(b[2] - b[0] for b in boxes.values()) * SCALE + 2 * m
    titles = {'port': 'PORT ELEVATION', 'plan': 'PLAN', 'stern': 'STERN'}
    y = m + 30
    body, tops = [], {}
    for view, groups in views.items():
        x0, y0, _, y1 = boxes[view]
        top = y
        tops[view] = (top, top + (y1 - y0) * SCALE)
        body.append(f'<text class="lbl" x="{m - 6:.0f}" y="{top - 22:.0f}">{titles[view]}</text>')
        body.append(f'<g id="v-{view}" fill="none" stroke-linecap="round" stroke-linejoin="round">')
        for key, g in groups.items():
            for kind in ('seam', 'sharp'):
                if not g[kind]:
                    continue
                colour = ACCENT if key == 'thrusters' else (SEAM if kind == 'seam' else INK)
                width_px = '.45' if kind == 'seam' else '.7'
                d = ' '.join('M' + ' L'.join(f'{m + (px - x0) * SCALE:.2f},{top + (y1 - py) * SCALE:.2f}'
                                             for px, py in line) for line in g[kind])
                body.append(f'<path class="{kind}" d="{d}" stroke="{colour}" stroke-width="{width_px}"/>')
        body.append('</g>')
        y = tops[view][1] + gap
    t, b = tops['port']
    body.append(f'<text class="dim" x="{width / 2:.0f}" y="{b + 24:.1f}" '
                f'text-anchor="middle">{long_:.1f} mm</text>')
    body.append(f'<text class="dim" x="{m - 24:.0f}" y="{(t + b) / 2:.0f}" text-anchor="end">{up:.1f}</text>')
    t, b = tops['plan']
    body.append(f'<text class="dim" x="{m - 24:.0f}" y="{(t + b) / 2:.0f}" text-anchor="end">{across:.1f}</text>')
    height = y - gap + m
    head = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0f} {height:.0f}" '
            f'width="{width:.0f}" height="{height:.0f}" role="img" aria-label="Orthographic '
            'elevations of the Arati hull: hidden-line drawings of the CAD solids">\n'
            '<style>text{font-family:ui-monospace,"SFMono-Regular",Menlo,monospace;fill:#8fa3bd} '
            '.lbl{font-size:10px;letter-spacing:.14em} .dim{font-size:9.5px;fill:#004eff}</style>')
    return '\n'.join([head, *body, '</svg>', ''])


# A REST solid and its dump part: bounding boxes this close, AND one to one.
# Measured on the shell hull (2026-12-22): 86 parts agree to 0.01 mm, two shell
# panels to 0.59 mm, and all seven propellers to 3.89 mm, always along the shaft
# at the hub, where the B-rep and Onshape's display mesh disagree.
MATCH_MM = 5.0


def named_from_dump(found, dump: Path):
    """(name, solid) for every solid of a REST STEP, in the STEP axes.

    Onshape's REST STEP folds a Part Studio's bodies into one product and names
    them all '0'. The dump of the same assembly has every instance's name and
    exact placement, so each solid takes the name of the instance whose bounding
    box it matches. A solid that matches none is refused, never guessed."""
    import numpy as np
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    _, rows = step_to_glb.read_dump(dump)
    boxes = np.asarray([r[4] for r in rows], float)
    t = gp_Trsf()       # (x, y, z)_step = (x, z, -y)_onshape, a rotation
    t.SetValues(1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0)
    out, taken = [], set()
    for _, _, shape, _, _ in found:
        ex = TopExp_Explorer(shape, TopAbs_SOLID)
        while ex.More():
            solid = BRepBuilderAPI_Transform(ex.Current(), t, True).Shape()
            ex.Next()
            b = Bnd_Box()
            BRepBndLib.AddOptimal_s(solid, b, False, False)   # tight: splines too
            err = np.abs(boxes - np.asarray(b.Get())).max(1)
            i = int(err.argmin())
            if err[i] > MATCH_MM:
                raise SystemExit(f'a solid matches no dump part (nearest {rows[i][0]}, '
                                 f'{err[i]:.2f} mm): not the same assembly?')
            if i in taken:
                raise SystemExit(f'two solids match {rows[i][1]}: the names would be guessed')
            taken.add(i)
            out.append((rows[i][0], solid))
    if len(taken) != len(rows):
        raise SystemExit(f'{len(rows) - len(taken)} dump parts have no solid: not the same assembly?')
    return out, boxes


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').split('\n')[0])
    ap.add_argument('step', type=Path)
    ap.add_argument('-o', '--out', type=Path, default=DEFAULT_OUT)
    ap.add_argument('--dump', type=Path,
                    help="the same assembly's onshape_dump.js output: names, axes, envelope")
    ap.add_argument('--origin-mm', type=float, nargs=3,
                    help="with --dump: the hull origin in the dump's axes")
    a = ap.parse_args(argv)
    _doc, st, ct = step_to_glb.read(a.step)
    found = step_to_glb.leaves(st, ct)
    if a.dump:
        if not a.origin_mm:
            raise SystemExit('--dump needs --origin-mm')
        named, boxes = named_from_dump(found, a.dump)
        origin = a.origin_mm
        envelope = [round(float(boxes[:, k + 3].max() - boxes[:, k].min()), 1) for k in range(3)]
    else:
        geo = yaml.safe_load(GEOMETRY.read_text())
        named = [(name, shape) for _, name, shape, _, _ in found]
        origin = geo['frame']['origin_in_step_mm']
        envelope = geo['envelope_mm']['vehicle']
    groups = {'hull': [], 'thrusters': []}
    for name, shape in named:
        groups['thrusters' if name.startswith(step_to_glb.THRUSTER_PARTS) else 'hull'].append(shape)
    views = {v: project(groups, origin, v) for v in VIEWS}
    a.out.write_text(svg(views, envelope))
    print(f'{len(named)} solids ({len(groups["thrusters"])} thruster parts) -> '
          f'{a.out} ({a.out.stat().st_size // 1024} KB)')


if __name__ == '__main__':
    main()
