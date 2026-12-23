#!/usr/bin/env python3
"""Does a prop standing on the floor pass for the floor? Rendered props, and a real seabed.

Rendered: a textured top at its own height over the floors of `synthetic_floor.py`, tracked through
five frames of a 0.12 s window as the node does (`ChainedTracks`), then the single fit against
`two_planes.floor_motion`. A window is wrong when it is off by over 10 % with 20 tracks or more.

Seabed (`--aqualoc ROOT`): real water, AQUALOC harbour, scored against its COLMAP path. Rough
ground has no two flat planes, so the rule should stay silent and the wrong share must not rise.
The scale of each 10 s is the single fit's own median, which favours the single fit.

Written before the run: take the rule if the rendered wrong count falls at least 5 times, no bare
floor changes, and the seabed's wrong share rises by under half a point.

    python3 tools/studies/objects_on_floor.py --seed 1
    python3 tools/studies/objects_on_floor.py --aqualoc ~/arati_data/datasets/aqualoc/harbor --seqs 1 2
"""
from __future__ import annotations

import argparse
import math
import pathlib
import sys

import cv2
import numpy as np

HERE = pathlib.Path(__file__).resolve()
sys.path[:0] = [str(HERE.parent), *(str(HERE.parents[2] / 'src' / p) for p in (
    'arati_vision', 'arati_localization', 'arati_control'))]
import synthetic_floor as sf  # noqa: E402
from arati_vision.flow.flow_constants import _LK_PARAMS  # noqa: E402
from arati_vision.flow.flow_features import ChainedTracks, detect_corners  # noqa: E402
from arati_vision.flow.flow_math import solve_planar_motion  # noqa: E402
from arati_vision.flow.two_planes import floor_motion  # noqa: E402

DT, STEPS, HEIGHT_M, NEED = 0.12, 4, 1.2, 20


def tracks(frames):
    corners = detect_corners(frames[0])
    if corners is None:
        return None
    chain = ChainedTracks(frames[0], corners, 0.0)
    for f in frames[1:]:
        chain.step(f, _LK_PARAMS, sf.FB_PX)
    p, q, st = chain.pairs()
    k = np.asarray(st).reshape(-1).astype(bool)
    return (p.reshape(-1, 2)[k], q.reshape(-1, 2)[k]) if k.sum() >= NEED else None


def both(p, q, dt, centre, turn=(0.0, 0.0)):
    """(the single fit, what the node uses), or None."""
    st, c = np.ones(len(p)), dict(cx=centre[0], cy=centre[1])
    one = solve_planar_motion(p, q, st, dt, **c)
    return (one, floor_motion(p, q, st, dt, turn_px=turn, **c) or one) if one.ok else None


def scene(floor, top, pos, prop_m, cover, at, rng):
    """The floor from HEIGHT_M, with a prop's top drawn over it at its own height."""
    img = sf.render(floor, pos, HEIGHT_M, rng=rng, noise=4.0)
    if cover:
        px = (HEIGHT_M - prop_m) / sf.F_PX
        near = sf.render(top, pos, HEIGHT_M - prop_m, rng=rng, noise=4.0)
        w, h = math.sqrt(cover) * sf.W / 2, math.sqrt(cover) * sf.H / 2
        cx, cy = sf.W / 2 + (at[0] - pos[0]) / px, sf.H / 2 - (at[1] - pos[1]) / px
        box = np.s_[max(0, int(cy - h)):int(cy + h), max(0, int(cx - w)):int(cx + w)]
        img[box] = near[box]
    return img


def rendered(seed: int, pairs: int) -> None:
    rng = np.random.default_rng(seed)
    floors = [sf.make_floor(k, rng) for k in ('tiles', 'grain', 'lane')]
    top = cv2.GaussianBlur(rng.normal(0, 1, floors[0].shape).astype(np.float32), (0, 0), 6)
    top = np.clip(128 + 300 * top, 0, 255).astype(np.float32)
    total = np.zeros(3, int)
    for cover, prop in [(0, 0)] + [(c, h) for c in (.3, .5, .7) for h in (.15, .3, .5)]:
        n = old = new = changed = 0
        for floor in floors * pairs:
            speed, way = rng.uniform(.1, .45), rng.uniform(0, 2 * math.pi)
            v = speed * np.array([math.cos(way), math.sin(way)])
            pos = np.array([rng.uniform(1.5, 6), rng.uniform(-1, 1)])
            at = pos + rng.uniform(-.15, .15, 2)
            got = tracks([scene(floor, top, pos + v * DT * k / STEPS, prop, cover, at, rng)
                          for k in range(STEPS + 1)])
            fits = got and both(*got, DT, ((sf.W - 1) / 2, (sf.H - 1) / 2))
            if not fits:
                continue
            truth = np.array([-v[0], v[1]]) * DT * sf.F_PX / HEIGHT_M
            bad = [f.n_inliers >= NEED and np.hypot(f.dx_px - truth[0], f.dy_px - truth[1])
                   > .1 * np.hypot(*truth) for f in fits]
            n, old, new, changed = n + 1, old + bad[0], new + bad[1], changed + (fits[1] is not fits[0])
        print(f'cover {cover:.1f} prop {prop:.2f} m: wrong {old:2d} -> {new:2d} of {n}, acted {changed}',
              flush=True)
        total += (n, old, new)
    print(f'seed {seed}: wrong {total[1]} -> {total[2]} of {total[0]}')


def seabed(root, seq_no: int, step=STEPS) -> None:
    import aqualoc_replay as aq
    seq = aq.load_sequence(pathlib.Path(root).expanduser(), seq_no)
    t, p, r = aq.gt_track(seq)
    r_ic, (fx, fy, cx, cy) = seq['T_imu_cam'][:3, :3], seq['K']
    k, d = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]), seq['dist'].reshape(4, 1)
    rows = []
    for i in range(50, len(seq['img_path']) - step - 1, max(step, len(seq['img_path']) // 700)):
        t0, t1 = seq['img_t'][i], seq['img_t'][i + step]
        j = int(np.searchsorted(t, (t0 + t1) / 2))
        if not 0 < j < len(t) or t[j] - t[j - 1] > .6:
            continue
        got = tracks([cv2.imread(str(seq['img_path'][i + m]), 0) for m in range(step + 1)])
        if got is None:
            continue
        a, b = (cv2.fisheye.undistortPoints(x.reshape(-1, 1, 2).astype(float), k, d, P=k).reshape(-1, 2)
                for x in got)
        w = r_ic.T @ aq.mean_gyro(seq, t0, t1)
        turn = np.array([-fx * w[1], fy * w[0]]) * (t1 - t0)
        fits = both(a, b, t1 - t0, (cx, cy), turn)
        if fits:
            v = r[j - 1].T @ ((p[j] - p[j - 1]) / (t[j] - t[j - 1]))
            rows.append((t0, *-v[:2], *(np.array([f.dx_px, f.dy_px]) - turn for f in fits),
                         fits[1].n_inliers, fits[1] is not fits[0]))
    when, truth = np.array([x[0] for x in rows]), np.array([x[1:3] for x in rows], float)
    old, new = (np.array([x[i] for x in rows]) for i in (3, 4))
    speed, shift = np.linalg.norm(truth, axis=1), np.linalg.norm(old, axis=1)
    ok = (shift > 4) & (speed > 1e-3)
    scale = np.array([np.median((shift / np.maximum(speed, 1e-9))[ok & (abs(when - x) < 5)])
                      if (ok & (abs(when - x) < 5)).sum() > 4 else np.nan for x in when])
    ok &= np.isfinite(scale)
    wrong = [np.linalg.norm(f / scale[:, None] - truth, axis=1) > .2 * speed for f in (old, new)]
    wrong[1] &= np.array([x[5] for x in rows]) >= NEED
    print(f'sequence {seq_no}: wrong {wrong[0][ok].sum()} -> {wrong[1][ok].sum()} of {ok.sum()}, '
          f'acted {np.array([x[6] for x in rows])[ok].sum()}', flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--pairs', type=int, default=24, help='windows per floor and condition')
    ap.add_argument('--aqualoc', help='AQUALOC harbour folder: score the seabed instead')
    ap.add_argument('--seqs', type=int, nargs='+', default=[1])
    a = ap.parse_args()
    if a.aqualoc:
        for n in a.seqs:
            seabed(a.aqualoc, n)
    else:
        rendered(a.seed, a.pairs)
    return 0


if __name__ == '__main__':
    sys.exit(main())
