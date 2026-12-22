#!/usr/bin/env python3
"""Turn the hull STEP into the GLB `pack_hull.py` reads, and its thruster table.

The CAD is exported from Onshape as STEP (AP242). This reads it with
OpenCascade, walks the assembly tree composing every placement, tessellates
each part in its own colour, and writes:

  * a GLB in metres, one node per part, one primitive per colour -- the input
    `tools/site/pack_hull.py` already packs into `docs/assets/cad/hull.arti`;
  * with `--thrusters`, a JSON table of every motor and propeller instance:
    its composed placement and bounding box, which is what
    `src/arati_control/config/hull_geometry.yaml` transcribes.

The STEP's own axes are kept: z is the 702 mm long axis with the axial unit at
+z, y is up, x is across -- the axes glTF and the site's viewer already use,
so nothing is rotated here.

What it cannot give: mass, centre of mass or inertia. Onshape assigns no
material to any part, and a STEP carries none. Once materials are assigned,
Onshape's mass-properties endpoint gives all three; until then
`hull_geometry.yaml` keeps them null.

OpenCascade is not a dependency of the stack. Install it in its own venv:

    python3 -m venv ~/.venvs/cad
    PYTHONNOUSERSITE=1 env -u PYTHONPATH ~/.venvs/cad/bin/python -m pip install cadquery-ocp 'numpy<2'
    PYTHONNOUSERSITE=1 env -u PYTHONPATH ~/.venvs/cad/bin/python -I \\
        tools/site/step_to_glb.py Arati.step -o hull.glb --thrusters thrusters.json \\
        --origin-mm -19.693 21.668 3.822
    python3 tools/site/pack_hull.py hull.glb
"""
import argparse
import hashlib
import json
import struct
from pathlib import Path

import numpy as np
try:  # OpenCascade is needed for a STEP, not for an Onshape dump
    from OCP.BRep import BRep_Tool
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepLib import BRepLib_ToolTriangulatedShape
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.Bnd import Bnd_Box
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_Label, TDF_LabelSequence
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import (XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_ColorTool,
                             XCAFDoc_DocumentTool)
except ImportError:
    BRep_Tool = None

GREY = (0.6, 0.6, 0.6)
THRUSTER_PARTS = ('A2212', 'T200')        # motor and propeller part-name prefixes


def read(path: Path):
    doc = TDocStd_Document(TCollection_ExtendedString('arati'))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    r.SetColorMode(True)
    if r.ReadFile(str(path)) != IFSelect_RetDone or not r.Transfer(doc):
        raise SystemExit(f'{path}: OpenCascade could not read it')
    # The document owns every label: it is returned so it outlives them.
    return (doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()),
            XCAFDoc_DocumentTool.ColorTool_s(doc.Main()))


def _name(label) -> str:
    a = TDataStd_Name()
    return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), a) else '?'


def _colour(ct, label, shape, inherited):
    c = Quantity_Color()
    for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
        # A label's colour is the static overload; a shape's is the method.
        if XCAFDoc_ColorTool.GetColor_s(label, kind, c) or ct.GetColor(shape, kind, c):
            return (c.Red(), c.Green(), c.Blue())
    return inherited


def leaves(st, ct):
    """(path, part name, located shape, rgb) for every part, placements composed."""
    out = []

    def walk(label, loc, path, rgb):
        rgb = _colour(ct, label, st.GetShape_s(label), rgb)
        if st.IsReference_s(label):
            ref = TDF_Label()
            st.GetReferredShape_s(label, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(label)), path + [_name(label)], rgb)
        elif st.IsAssembly_s(label):
            kids = TDF_LabelSequence()
            st.GetComponents_s(label, kids)
            for i in range(1, kids.Length() + 1):
                walk(kids.Value(i), loc, path + [_name(label)], rgb)
        else:
            out.append((path, _name(label), st.GetShape_s(label).Moved(loc), loc,
                        rgb or GREY))

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), [], None)
    return out


def tessellate(shape, ct, rgb, deflection_mm: float, angle_rad: float):
    """{rgb: (verts mm Nx3, unit normals Nx3, tris Mx3)} for one part, per face colour.

    The normals are the B-rep surface's own at each node, not a triangle's:
    a curved fairing shades smooth however coarse its triangles, and every
    CAD face keeps its own vertices, so a machined edge stays sharp."""
    BRepMesh_IncrementalMesh(shape, deflection_mm, False, angle_rad, True)
    groups = {}
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face_s(ex.Current())
        ex.Next()
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None:
            continue
        t = loc.Transformation()
        v = np.array([[p.X(), p.Y(), p.Z()] for p in
                      (tri.Node(i).Transformed(t) for i in range(1, tri.NbNodes() + 1))])
        BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, tri)
        n = np.array([[d.X(), d.Y(), d.Z()] for d in
                      (tri.Normal(i).Transformed(t) for i in range(1, tri.NbNodes() + 1))])
        f = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
        if face.Orientation() == TopAbs_REVERSED:
            f = f[:, ::-1]
            n = -n
        c = Quantity_Color()
        key = (tuple(round(x, 4) for x in (c.Red(), c.Green(), c.Blue()))
               if ct.GetColor(face, XCAFDoc_ColorSurf, c) else tuple(round(x, 4) for x in rgb))
        vs, ns, fs = groups.setdefault(key, ([], [], []))
        fs.append(f + sum(len(x) for x in vs))
        vs.append(v)
        ns.append(n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12))
    return {k: (np.vstack(v), np.vstack(n), np.vstack(f)) for k, (v, n, f) in groups.items()}


def write_glb(parts, out: Path, origin_mm=(0.0, 0.0, 0.0)) -> None:
    """parts: [(name, {rgb: (verts mm, normals, tris)})] -> a GLB in metres, about `origin_mm`."""
    blob, views, accessors, meshes, nodes, materials, mat_of = b'', [], [], [], [], [], {}

    def add(arr, target, comp, kind):
        nonlocal blob
        data = arr.tobytes()
        views.append({'buffer': 0, 'byteOffset': len(blob), 'byteLength': len(data),
                      'target': target})
        acc = {'bufferView': len(views) - 1, 'componentType': comp, 'count': len(arr),
               'type': kind}
        if kind == 'VEC3':
            acc['min'] = arr.min(0).tolist()
            acc['max'] = arr.max(0).tolist()
        accessors.append(acc)
        blob += data + b'\0' * (-len(data) % 4)
        return len(accessors) - 1

    for name, groups in parts:
        prims = []
        for rgb, (v, n, f) in groups.items():
            if rgb not in mat_of:
                mat_of[rgb] = len(materials)
                materials.append({'pbrMetallicRoughness': {
                    'baseColorFactor': [*rgb, 1.0], 'metallicFactor': 0.0}})
            local = (v - np.asarray(origin_mm)) / 1000.0
            prims.append({'attributes': {'POSITION': add(local.astype('<f4'), 34962, 5126, 'VEC3'),
                                         'NORMAL': add(n.astype('<f4'), 34962, 5126, 'VEC3')},
                          'indices': add(f.astype('<u4').ravel(), 34963, 5125, 'SCALAR'),
                          'material': mat_of[rgb]})
        if prims:
            meshes.append({'name': name, 'primitives': prims})
            nodes.append({'name': name, 'mesh': len(meshes) - 1})
    gltf = {'asset': {'version': '2.0', 'generator': 'arati step_to_glb.py'},
            'scene': 0, 'scenes': [{'nodes': list(range(len(nodes)))}], 'nodes': nodes,
            'meshes': meshes, 'materials': materials, 'accessors': accessors,
            'bufferViews': views, 'buffers': [{'byteLength': len(blob)}]}
    j = json.dumps(gltf, separators=(',', ':')).encode()
    j += b' ' * (-len(j) % 4)
    out.write_bytes(struct.pack('<4sII', b'glTF', 2, 12 + 8 + len(j) + 8 + len(blob))
                    + struct.pack('<I4s', len(j), b'JSON') + j
                    + struct.pack('<I4s', len(blob), b'BIN\0') + blob)


def _bbox(shape):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    return [round(v, 3) for v in b.Get()]


def step_rows(found):
    """(part, path, origin mm, rotation, bbox mm) for every STEP leaf."""
    for path, name, shape, loc, _ in found:
        t = loc.Transformation()
        yield (name, '/'.join(path), [t.Value(i, 4) for i in (1, 2, 3)],
               [[t.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)], _bbox(shape))


def thruster_table(rows_in, source: Path, origin_mm) -> dict:
    rows = []
    o = np.asarray(origin_mm)
    for name, path, origin, rotation, bbox in rows_in:
        if not name.startswith(THRUSTER_PARTS):
            continue
        rows.append({'part': name, 'path': path,
                     'origin_mm': [round(origin[i] - o[i], 3) for i in range(3)],
                     'rotation': [[round(x, 6) for x in r] for r in rotation],
                     'bbox_mm': [round(v - o[k % 3], 3) for k, v in enumerate(bbox)]})
    return {'source': source.name,
            'sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
            'frame': 'STEP axes: z long (axial unit at +z), y up, x across; millimetres',
            'origin_in_step_mm': [float(v) for v in o],
            'parts': rows}


def read_dump(path: Path):
    """Parts and table rows from `tools/site/onshape_dump.js`'s output.

    The dump is already in the STEP axes and millimetres, with Onshape's own
    vertex normals and its linear body colours, so it feeds `write_glb` as is."""
    raw = path.read_bytes()
    n = struct.unpack_from('<I', raw)[0]
    head = json.loads(raw[4:4 + n])
    off = 4 + n
    nv = sum(p['vertices'] for i in head['instances'] for p in i['prims'])
    nt = sum(p['indices'] for i in head['instances'] for p in i['prims'])
    v = np.frombuffer(raw, '<f4', 3 * nv, off).reshape(-1, 3).astype(float)
    nrm = np.frombuffer(raw, '<f4', 3 * nv, off + 12 * nv).reshape(-1, 3).astype(float)
    tri = np.frombuffer(raw, '<u4', nt, off + 24 * nv)
    parts, rows = [], []
    for inst in head['instances']:
        groups, lo, hi = {}, np.full(3, np.inf), np.full(3, -np.inf)
        for p in inst['prims']:
            a, b = p['vertex_offset'], p['vertex_offset'] + p['vertices']
            f = tri[p['index_offset']:p['index_offset'] + p['indices']].reshape(-1, 3) - a
            vs, ns, fs = groups.setdefault(tuple(p['rgb']), ([], [], []))
            fs.append(f + sum(len(x) for x in vs))
            vs.append(v[a:b])
            ns.append(nrm[a:b] / np.maximum(np.linalg.norm(nrm[a:b], axis=1, keepdims=True), 1e-12))
            lo, hi = np.minimum(lo, v[a:b].min(0)), np.maximum(hi, v[a:b].max(0))
        parts.append((inst['name'], {k: (np.vstack(a), np.vstack(b), np.vstack(c))
                                     for k, (a, b, c) in groups.items()}))
        rows.append((inst['name'], inst['instance'], inst['origin_mm'], inst['rotation'],
                     [*lo.round(3), *hi.round(3)]))
    return parts, rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('step', type=Path, help='a STEP export, or an Onshape dump with --dump')
    ap.add_argument('--dump', action='store_true',
                    help='the input is tools/site/onshape_dump.js output, not a STEP')
    ap.add_argument('-o', '--out', type=Path, required=True, help='the GLB to write')
    ap.add_argument('--thrusters', type=Path, help='also write the motor/propeller table')
    # The B-rep normals make the hull shade smooth; the deflection only sets
    # how round a silhouette is. Measured on a 2800 px close-up (measured-bars
    # §115): 0.15 rad / 0.1 mm differs from 0.1 rad / 0.05 mm on 0.05 % of
    # pixels, all on silhouettes, at half the size (23 MB against 49 MB).
    ap.add_argument('--deflection-mm', type=float, default=0.1)
    ap.add_argument('--angle-rad', type=float, default=0.15)
    ap.add_argument('--origin-mm', type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    help='STEP point that becomes the origin of the GLB and the table')
    a = ap.parse_args(argv)
    if a.dump:
        parts, rows = read_dump(a.step)
    else:
        if BRep_Tool is None:
            raise SystemExit('reading a STEP needs OpenCascade: see this file\'s docstring')
        _doc, st, ct = read(a.step)
        found = leaves(st, ct)
        parts = [(name, tessellate(shape, ct, rgb, a.deflection_mm, a.angle_rad))
                 for _, name, shape, _, rgb in found]
        rows = list(step_rows(found))
    write_glb(parts, a.out, a.origin_mm)
    tris = sum(len(f) for _, g in parts for _, _, f in g.values())
    print(f'{len(parts)} parts, {tris:,} triangles -> {a.out}')
    if a.thrusters:
        a.thrusters.write_text(json.dumps(thruster_table(rows, a.step, a.origin_mm),
                                          indent=1) + '\n')
        print(f'thruster table -> {a.thrusters}')


if __name__ == '__main__':
    main()
