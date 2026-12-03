#!/usr/bin/env python3
"""Pack a GLB hull export into the compact .mgla container the site's viewer reads.

The GLB comes from `tools/site/step_to_glb.py`, which reads the STEP export
and writes it in metres about the hull-axis origin of `hull_geometry.yaml`, so
the mesh and the thruster table share one frame, with the B-rep's own surface
normal at every node.
This welds duplicate vertices, quantises positions to int16 against the model's
bounding sphere (0.01 mm on this hull) and normals to int8, and keeps the CAD's
full tessellation: the site shows the hull at full quality.

    python3 tools/site/pack_hull.py hull.glb [--cell-mm 0.05] [-o docs/assets/cad/hull.mgla]

Container (version 5):
    'MGLA' | u16 version | u16 4 | u32 verts | u32 tris
    f32 centre[3] | f32 scale | u16 parts | f32 dir[3]*parts
    planes(int16 x[verts], y[verts], z[verts])
    uint8 r[verts], g[verts], b[verts] | uint8 part[verts]
    int8 nx[verts], ny[verts], nz[verts]
    planes(uint32 code[3*tris])

Version 5 holds exactly the geometry version 4 did, arranged so that gzip (which
GitHub Pages applies, and git applies to every blob) can find its patterns:
7.7 MB gzipped became 4.7 at the same triangles (measured-bars 115). Three
moves, each undone by the readers in a few lines:
  - vertices are numbered in the order the triangles first use them, so a
    vertex's neighbours in the file are its neighbours on the hull;
  - each index is stored as `code = next - index`, where `next` is the number
    of vertices used so far: a vertex used for the first time is code 0, and a
    recent one a small number. Read back as index = next - code, next += 1 on 0;
  - `planes(a)` stores every item's first byte, then every second byte, and so
    on, so the near-constant high bytes sit together. Attributes are stored
    per component (all x, then all y, then all z) for the same reason.

Colour comes from each primitive's own glTF material, so the hull renders in
the livery it is built in. Welding runs INSIDE each material group and only
joins vertices whose normals agree, so a colour boundary does not smear and a
machined edge stays sharp while a curved fairing shades smooth.
"""
import argparse, gzip, json, struct, sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
DEFAULT_OUT = REPO / "docs" / "assets" / "cad" / "hull.mgla"
VIEWER = REPO / "docs" / "assets" / "hull-viewer.js"


def viewer_max_parts(viewer: Path = VIEWER) -> int:
    """How many bodies the site's viewer can explode, read from the viewer itself.

    Its shader holds one explode direction per body in a fixed uniform array.
    It once held 64 and padded the table to fit, so a 72-body hull packed
    cleanly and eight bodies silently never moved."""
    import re
    m = re.search(r"const MAX_PARTS = (\d+);", viewer.read_text())
    if not m:
        raise SystemExit(f"{viewer}: no MAX_PARTS line; cannot check the body count")
    return int(m.group(1))

_CTYPE = {5120: "b", 5121: "B", 5122: "h", 5123: "H", 5125: "I", 5126: "f"}
_NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def _read_glb(path: Path):
    data = path.read_bytes()
    if data[:4] != b"glTF":
        raise SystemExit(f"{path}: not a GLB")
    off, chunks = 12, {}
    while off < len(data):
        length, kind = struct.unpack_from("<II", data, off)
        off += 8
        chunks[kind] = data[off:off + length]
        off += length
    return json.loads(chunks[0x4E4F534A]), chunks[0x004E4942]


def _node_matrix(node):
    if "matrix" in node:
        return np.array(node["matrix"]).reshape(4, 4).T
    m = np.eye(4)
    if "scale" in node:
        m = np.diag(list(node["scale"]) + [1.0]) @ m
    if "rotation" in node:
        x, y, z, w = node["rotation"]
        rot = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        t = np.eye(4)
        t[:3, :3] = rot
        m = t @ m
    if "translation" in node:
        t = np.eye(4)
        t[:3, 3] = node["translation"]
        m = t @ m
    return m


def load_mesh(path: Path):
    """Return [(body, rgb, verts Nx3 metres, normals Nx3, faces Mx3)], one per material."""
    gltf, blob = _read_glb(path)

    def accessor(i):
        acc = gltf["accessors"][i]
        # A default onshape export lands here, and it used to do so as a bare
        # `KeyError: 'bufferView'` twelve frames deep. Onshape emits
        # KHR_draco_mesh_compression unless you turn it off, and a Draco primitive
        # keeps its bufferView inside the extension rather than on the accessor --
        # so every accessor in the file looks malformed.
        #
        # And for geometry you do not need a mesh at all. `step_to_glb.py
        # --thrusters` reads every motor and propeller placement out of the STEP
        # assembly. THIS tool only exists to make a small mesh for the web
        # viewer, and a mesh it decimates must never be used as a metrology
        # source: that is where the retracted 346.6 / 520.4 mm pair separations
        # came from, against the earlier CAD's true 350.0 / 519.0 (measured-bars 115).
        if "bufferView" not in acc:
            draco = "KHR_draco_mesh_compression" in gltf.get("extensionsRequired", [])
            raise SystemExit(
                "this GLB's vertex data is compressed"
                + (" (KHR_draco_mesh_compression)" if draco else "")
                + " and this packer does not decode it.\n"
                "  * export the CAD as STEP instead and convert it with\n"
                "        tools/site/step_to_glb.py Mongla.step -o hull.glb\n"
                "    which writes an uncompressed GLB in the right frame;\n"
                "  * for THRUSTER GEOMETRY add --thrusters: it reads the\n"
                "    placements from the assembly, not from a mesh.")
        view = gltf["bufferViews"][acc["bufferView"]]
        start = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
        count = acc["count"] * _NCOMP[acc["type"]]
        if acc.get("normalized") or "KHR_mesh_quantization" in gltf.get("extensionsUsed", []):
            raise SystemExit("quantised accessors are not supported: export without --quantize")
        arr = np.frombuffer(blob, dtype=np.dtype(_CTYPE[acc["componentType"]]),
                            count=count, offset=start)
        return arr.reshape(acc["count"], _NCOMP[acc["type"]])

    def base_colour(mat_index):
        if mat_index is None or mat_index < 0:
            return (204, 204, 204)
        pbr = gltf["materials"][mat_index].get("pbrMetallicRoughness", {})
        f = pbr.get("baseColorFactor", [0.8, 0.8, 0.8, 1.0])
        return tuple(int(round(max(0.0, min(1.0, c)) * 255)) for c in f[:3])

    groups = []           # (body_index, rgb, verts, normals, faces)

    def walk(idx, parent, body):
        node = gltf["nodes"][idx]
        m = parent @ _node_matrix(node)
        if "mesh" in node:
            body = len(groups) if body is None else body
            per_colour = {}
            for prim in gltf["meshes"][node["mesh"]]["primitives"]:
                pos = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
                pos = (m[:3, :3] @ pos.T).T + m[:3, 3]
                if "NORMAL" not in prim["attributes"]:
                    raise SystemExit("this GLB has no normals; write it with "
                                     "tools/site/step_to_glb.py, which takes them from the B-rep")
                nrm = accessor(prim["attributes"]["NORMAL"]).astype(np.float64)
                nrm = (np.linalg.inv(m[:3, :3]).T @ nrm.T).T
                nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
                tri = accessor(prim["indices"]).ravel().astype(np.int64).reshape(-1, 3)
                key = base_colour(prim.get("material"))
                v, n, f = per_colour.setdefault(key, ([], [], []))
                f.append(tri + sum(len(x) for x in v))
                v.append(pos)
                n.append(nrm)
            for rgb, (v, n, f) in per_colour.items():
                groups.append((body, rgb, np.vstack(v), np.vstack(n), np.vstack(f)))
        for child in node.get("children", []):
            walk(child, m, body)

    scene = gltf["scenes"][gltf.get("scene", 0)]
    for idx in scene["nodes"]:
        walk(idx, np.eye(4), None)
    return groups


def cluster(verts, normals, faces, cell_m):
    """Weld vertices that share a cell_m cube AND a normal (to about 2 degrees).

    The normal is part of the key: welding across a machined edge would
    average its two faces' normals and round the edge off."""
    lo = verts.min(0)
    grid = np.floor((verts - lo) / cell_m).astype(np.int64)
    ngrid = np.round(normals * 32).astype(np.int64)
    key = np.hstack([grid, ngrid])
    _, inverse = np.unique(key, axis=0, return_inverse=True)
    inverse = inverse.ravel()
    count = np.bincount(inverse)[:, None]
    merged = np.zeros((len(count), 3))
    np.add.at(merged, inverse, verts)
    merged /= count
    mn = np.zeros((len(count), 3))
    np.add.at(mn, inverse, normals)
    mn /= np.maximum(np.linalg.norm(mn, axis=1, keepdims=True), 1e-12)
    tri = inverse[faces]
    keep = (tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])
    return merged, mn, tri[keep]


def planes(a: np.ndarray) -> bytes:
    """Byte i of every item, for i = 0 .. itemsize - 1 (little-endian items)."""
    a = np.ascontiguousarray(a)
    return a.view(np.uint8).reshape(-1, a.itemsize).T.tobytes()


def first_use_order(faces: np.ndarray, nv: int) -> np.ndarray:
    """Old vertex ids, in the order the index buffer first names them; unused last."""
    flat = faces.reshape(-1)
    used, first = np.unique(flat, return_index=True)
    order = used[np.argsort(first, kind="stable")]
    return np.concatenate([order, np.setdiff1d(np.arange(nv), used)])


def index_codes(faces: np.ndarray) -> np.ndarray:
    """`next - index` per index; `faces` must already be in first-use numbering."""
    flat = faces.reshape(-1).astype(np.int64)
    nxt = np.concatenate([[0], np.maximum.accumulate(flat)[:-1] + 1])
    code = nxt - flat
    if code.min() < 0:
        raise ValueError("faces are not in first-use order")
    return code.astype("<u4")


def decode_indices(code: np.ndarray) -> np.ndarray:
    """The inverse of `index_codes`: index = next - code, next counts the zeros."""
    zero = (code == 0).astype(np.int64)
    return np.cumsum(zero) - zero - code.astype(np.int64)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("glb", type=Path, help="GLB exported from CAD, Y-up, uncompressed")
    ap.add_argument("--cell-mm", type=float, default=0.05,
                    help="weld cell in mm (default 0.05: joins duplicates only, "
                         "drops no detail of the CAD's tessellation)")
    ap.add_argument("-o", "--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args(argv)

    groups = load_mesh(args.glb)
    bodies = sorted({b for b, _, _, _, _ in groups})
    remap = {b: i for i, b in enumerate(bodies)}
    if len(bodies) > 255:
        raise SystemExit(f"{len(bodies)} bodies; the part id is one byte")
    if len(bodies) > viewer_max_parts():
        raise SystemExit(f"{len(bodies)} bodies; the site viewer explodes at most "
                         f"{viewer_max_parts()} (MAX_PARTS in {VIEWER.name})")
    print(f"in   {sum(len(f) for *_, f in groups):>8,} tris  "
          f"{sum(len(v) for _, _, v, _, _ in groups):>8,} verts  "
          f"across {len(bodies)} bodies")

    V, N, F, C, P, base = [], [], [], [], [], 0
    for body, rgb, gv, gn, gf in groups:
        cv, cn, cf = cluster(gv, gn, gf, args.cell_mm / 1000.0)
        F.append(cf + base)
        V.append(cv)
        N.append(cn)
        C.append(np.tile(np.array(rgb, dtype=np.uint8), (len(cv), 1)))
        P.append(np.full(len(cv), remap[body], dtype=np.uint8))
        base += len(cv)
    verts, faces, normals = np.vstack(V), np.vstack(F), np.vstack(N)
    colours, parts = np.vstack(C), np.concatenate(P)
    print(f"out  {len(faces):>8,} tris  {len(verts):>8,} verts   (cell {args.cell_mm} mm)")

    lo, hi = verts.min(0), verts.max(0)
    size_mm = (hi - lo) * 1000
    print(f"bbox {size_mm[0]:.1f} x {size_mm[1]:.1f} x {size_mm[2]:.1f} mm")

    centre = (lo + hi) / 2
    scale = float((hi - lo).max() / 2)

    # one unit explode direction per body: radial from the hull centroid to the
    # body's own centre. A body sitting ON the centreline has no radial
    # direction at all, so it is pushed along the long axis instead -- otherwise
    # the pressure can and the nose thruster would never leave the middle.
    dirs = np.zeros((len(bodies), 3), dtype=np.float32)
    for i in range(len(bodies)):
        sel = parts == i
        c = (verts[sel].min(0) + verts[sel].max(0)) / 2 - centre
        radial = c.copy(); radial[2] = 0.0
        n = np.linalg.norm(radial)
        if n < 0.012:                      # within 12 mm of the axis
            d = np.array([0.0, 0.0, 1.0 if c[2] >= 0 else -1.0])
        else:
            d = radial / n
        dirs[i] = d
    quant = np.clip(np.round((verts - centre) / scale * 32767), -32767, 32767).astype("<i2")
    nq = np.clip(np.round(normals * 127), -127, 127).astype("i1")

    order = first_use_order(faces, len(verts))
    renumber = np.empty(len(verts), dtype=np.int64)
    renumber[order] = np.arange(len(verts))
    codes = index_codes(renumber[faces])
    soa = lambda a: np.ascontiguousarray(a[order].T)        # all x, then all y, ...

    header = struct.pack("<4sHHII3ffH", b"MGLA", 5, 4,
                         len(verts), len(faces), *centre, scale, len(bodies))
    blob = (header + dirs.astype("<f4").tobytes()
            + planes(soa(quant)) + soa(colours).tobytes() + parts[order].tobytes()
            + soa(nq).tobytes() + planes(codes))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(blob)
    shown = (args.out.resolve().relative_to(REPO)
             if args.out.resolve().is_relative_to(REPO) else args.out)
    print(f"wrote {shown}  {len(blob) / 1024:.0f} KB "
          f"({len(gzip.compress(blob, 9)) / 1024:.0f} KB gzipped)")


if __name__ == "__main__":
    sys.exit(main())
