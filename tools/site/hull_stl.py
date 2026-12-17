#!/usr/bin/env python3
"""The CAD hull as a small binary STL, which GitHub opens in its own 3D viewer.

GitHub renders an `.stl` file as a model you can turn with the mouse, so the
README links one: the reader turns the real hull without leaving the repository.
The source is `docs/assets/cad/hull.mgla` (`pack_hull.py`, 1.18 million
triangles from `Mongla.step`), read back here and reduced by vertex clustering:
every vertex in one cell of `--cell-mm` becomes their mean, and the triangles
that collapse are dropped. 4 mm keeps the tunnels, the nose and the tail whole at
about 45 000 triangles and 2.2 MB; 6 mm opened holes in the faired ends.

    python3 tools/site/hull_stl.py [--cell-mm 4] [-o docs/assets/cad/mongla-hull.stl]
"""
import argparse
import gzip
import struct
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def _planes(raw: bytes, at: int, n: int, width: int) -> tuple[np.ndarray, int]:
    """Undo `planes()`: every item's first byte, then every second byte, and so on."""
    b = np.frombuffer(raw, np.uint8, n * width, at).reshape(width, n)
    out = np.zeros(n, np.uint64)
    for k in range(width):
        out |= b[k].astype(np.uint64) << np.uint64(8 * k)
    return out, at + n * width


def read_mgla(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """(positions in metres, triangles) from a version 5 container."""
    raw = path.read_bytes()
    if raw[:2] == b'\x1f\x8b':
        raw = gzip.decompress(raw)
    if raw[:4] != b'MGLA':
        raise ValueError(f'{path} is not an MGLA container')
    version, _ = struct.unpack_from('<HH', raw, 4)
    if version != 5:
        raise ValueError(f'{path}: container version {version}, this reads 5')
    verts, tris = struct.unpack_from('<II', raw, 8)
    centre = np.array(struct.unpack_from('<3f', raw, 16))
    scale, = struct.unpack_from('<f', raw, 28)
    parts, = struct.unpack_from('<H', raw, 32)
    at = 34 + 12 * parts
    q, at = _planes(raw, at, 3 * verts, 2)
    pos = q.astype(np.uint16).view(np.int16).reshape(3, verts).T / 32767.0 * scale + centre
    at += 3 * verts + verts + 3 * verts           # colour, part, normal: not in an STL
    code, at = _planes(raw, at, 3 * tris, 4)
    idx = np.empty(3 * tris, np.int64)
    nxt = 0
    for i, c in enumerate(code.astype(np.int64)):
        if c == 0:
            idx[i] = nxt
            nxt += 1
        else:
            idx[i] = nxt - c
    return pos, idx.reshape(tris, 3)


def cluster(pos: np.ndarray, tri: np.ndarray, cell_m: float) -> tuple[np.ndarray, np.ndarray]:
    """Vertex clustering: one vertex per occupied cell, collapsed triangles dropped."""
    _, inv, count = np.unique(np.floor(pos / cell_m).astype(np.int64), axis=0,
                              return_inverse=True, return_counts=True)
    inv = inv.ravel()
    merged = np.zeros((count.size, 3))
    np.add.at(merged, inv, pos)
    merged /= count[:, None]
    t = inv[tri]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
    _, first = np.unique(np.sort(t, 1), axis=0, return_index=True)
    return merged, t[np.sort(first)]


def write_stl(out: Path, pos: np.ndarray, tri: np.ndarray) -> int:
    a, b, c = pos[tri[:, 0]], pos[tri[:, 1]], pos[tri[:, 2]]
    n = np.cross(b - a, c - a)
    length = np.linalg.norm(n, axis=1)
    keep = length > 1e-12
    rec = np.zeros(int(keep.sum()), dtype=[('n', '<f4', 3), ('a', '<f4', 3), ('b', '<f4', 3),
                                           ('c', '<f4', 3), ('x', '<u2')])
    rec['n'] = n[keep] / length[keep, None]
    rec['a'], rec['b'], rec['c'] = a[keep] * 1000, b[keep] * 1000, c[keep] * 1000   # mm
    with out.open('wb') as f:
        f.write(b'Mongla hull, from Mongla.step by tools/site/hull_stl.py'.ljust(80, b' '))
        f.write(struct.pack('<I', rec.size))
        f.write(rec.tobytes())
    return rec.size


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--cell-mm', type=float, default=4.0)
    ap.add_argument('--source', type=Path, default=ROOT / 'docs/assets/cad/hull.mgla')
    ap.add_argument('-o', '--out', type=Path, default=ROOT / 'docs/assets/cad/mongla-hull.stl')
    args = ap.parse_args()
    pos, tri = read_mgla(args.source)
    small, kept = cluster(pos, tri, args.cell_mm / 1000.0)
    n = write_stl(args.out, small, kept)
    size = pos.max(0) - pos.min(0)
    print(f'{len(tri)} triangles -> {n}, hull {size[0]*1000:.1f} x {size[1]*1000:.1f} x '
          f'{size[2]*1000:.1f} mm -> {args.out.relative_to(ROOT)} '
          f'({args.out.stat().st_size / 1e6:.1f} MB)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
