#!/usr/bin/env python3
"""The floor measured by a dive, scored on real water (measured-bars 140).

`flow/dive_floor.py` gets the depth of the floor from how the picture grows on the way
down. This runs that module on AQUALOC's harbour sequences: a downward camera under
water, its barometer, and a camera path from COLMAP that neither of them saw.

    python3 tools/studies/dive_floor_replay.py --root ~/arati_data/datasets/aqualoc/harbor
    python3 tools/studies/dive_floor_replay.py --root ... --seqs 3     # the longest descent

The truth for the height is the tracks of each interval triangulated on that path. Every
unbroken descent is scored twice: with the path as the depth (is the method right?) and
with the sequence's own barometer (is the sigma honest?). Levelling uses the path's
attitude, because the dataset has no attitude of its own.

Rule: at least one descent is large enough for the node to accept (sigma under 10 %),
and none it accepts is off by over 3 sigma. Exit 1 otherwise. The median over every
descent is printed and not judged: most are dips of a few centimetres.
"""
from __future__ import annotations

import argparse
import multiprocessing as mp
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2] / 'src' / 'arati_vision')]

import aqualoc_replay as aqualoc                                   # noqa: E402
from arati_vision.flow import dive_floor                            # noqa: E402
from arati_vision.flow.dive_pictures import DivePictures            # noqa: E402
from arati_vision.flow.flow_constants import _LK_PARAMS             # noqa: E402
from arati_vision.flow.flow_features import ChainedTracks, detect_corners   # noqa: E402

STEP = 5                        # frames per interval: the ground truth is every fifth
ACCEPT = 0.10                   # flow_dive.DIVE_SIGMA_FRAC


def _down(seq, t, R):
    """Gravity in the path's world: the mean specific force, turned into it."""
    Ric, acc = seq['T_imu_cam'][:3, :3], []
    for j, tj in enumerate(t):
        near = np.abs(seq['imu_t'] - tj) < .05
        if near.any():
            acc.append(R[j] @ Ric.T @ seq['accel'][near].mean(0))
    g = -np.mean(acc, 0)
    return g / np.linalg.norm(g)


def _level(rays, R, down):
    """Rays turned so the lens points along gravity (the shortest turn)."""
    d = R.T @ down
    a = np.cross(d, [0, 0, 1.])
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    turn = np.eye(3) + K + K @ K / (1 + d[2])
    if rays is None:
        return turn
    v = np.c_[rays, np.ones(len(rays))] @ turn.T
    return v[:, :2] / v[:, 2:]


def intervals(args):
    """One sequence -> (t0, t1, growth, true height, barometer pair, path-depth pair)."""
    root, n, tracker = args
    cv2.setNumThreads(1)
    seq = aqualoc.load_sequence(Path(root), n)
    t, p, R = aqualoc.gt_track(seq)
    down = _down(seq, t, R)
    good = (seq['depth'] > .5) & (seq['depth'] < 12)               # the file has -266 m outliers
    baro = np.interp(t, seq['depth_t'][good], seq['depth'][good])
    path = p @ down
    path += np.median(baro) - np.median(path)
    fx, fy, cx, cy = seq['K']
    K, D = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]), seq['dist'].reshape(4, 1)
    idx = seq['gt'][:, 0].astype(int)

    def true(px):
        return cv2.fisheye.undistortPoints(np.asarray(px, float).reshape(-1, 1, 2), K, D, P=K).reshape(-1, 2)
    see = DivePictures(true, (fx, fy), (cx, cy))

    def picture(i):
        return cv2.imread(str(seq['img_path'][i]), 0)

    def rays(px):
        return cv2.fisheye.undistortPoints(np.asarray(px, float).reshape(-1, 1, 2), K, D).reshape(-1, 2)

    out = []
    for j in range(len(idx) - 1):
        g, h = None, np.nan
        if idx[j + 1] - idx[j] == STEP:
            first = picture(idx[j])
            tracks = ChainedTracks(first, detect_corners(first), 0.)
            for k in range(1, STEP + 1):
                last = picture(idx[j] + k)
                tracks.step(last, _LK_PARAMS, 2., k)
            a, b, st = tracks.pairs()
            ok = np.zeros(0, bool) if st is None else st.reshape(-1).astype(bool)
            got = dive_floor.refine(first, last, a[ok], b[ok]) if ok.sum() >= 20 else None
            if got is not None:
                r0, r1 = rays(got[0]), rays(got[1])
                g = dive_floor.growth(_level(r0, R[j], down), _level(r1, R[j + 1], down), fx)
                if not tracker:
                    g = see.growth(see.take(first), _level(None, R[j], down), see.take(last),
                                   _level(None, R[j + 1], down), (baro[j + 1] - baro[j]) / 1.5)
                h = _true_height(r0, r1, R[j], R[j + 1], p[j + 1] - p[j], down)
        out.append((t[j], t[j + 1], g, h, (baro[j], baro[j + 1]), (path[j], path[j + 1])))
    return n, out


def _true_height(r0, r1, R0, R1, base, down):
    if np.linalg.norm(base - down * (base @ down)) < .03:
        return np.nan                                              # too little parallax
    v0, v1 = (np.c_[r, np.ones(len(r))] @ R.T for r, R in ((r0, R0), (r1, R1)))
    c = np.cross(v0, v1)
    far = np.einsum('ij,ij->i', np.cross(base, v1), c) / np.einsum('ij,ij->i', c, c)
    keep = (far > .2) & (far < 8)
    return np.median((v0 * far[:, None])[keep] @ down) if keep.sum() > 15 else np.nan


def floors(rows, which):
    """(error, sigma, dive) of each unbroken descent, all as fractions of its height."""
    runs, run = [], []
    for r in rows + [(np.inf, np.inf, None)]:
        if r[2] is None or (run and abs(r[0] - run[-1][1]) > 1e-3):
            runs, run = (runs + [run] if len(run) > 3 else runs), []
        if r[2] is not None:
            run.append(r)
    for run in runs:
        f = dive_floor.DiveFloor(.003 if which == 5 else dive_floor.DEPTH_SIGMA_M)
        for r in run:
            f.add(r[0], r[1], r[2], *r[which])
        h = np.array([r[3] for r in run])
        if f.best is None or np.isfinite(h).sum() < 3:
            continue
        truth = np.nanmedian(h + [r[which][0] for r in run])
        H = np.nanmedian(h)
        yield (f.best.depth_m - truth) / H, f.best.sigma_m / H, f.best.dive_m


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--root', required=True)
    ap.add_argument('--seqs', type=int, nargs='+', default=list(range(1, 8)))
    ap.add_argument('--tracker', action='store_true', help='growth from tracked points, as before section 164')
    ap.add_argument('--jobs', type=int, default=7)
    a = ap.parse_args()
    with mp.get_context('fork').Pool(min(a.jobs, len(a.seqs))) as pool:
        rows = dict(pool.map(intervals, [(a.root, n, a.tracker) for n in a.seqs], chunksize=1))
    every = [r for n in a.seqs for r in rows[n] if np.isfinite(r[3])]
    said = [r for r in every if r[2] is not None]
    off = np.array([100 * (r[2][0] - np.log(r[3] / (r[3] - (r[5][1] - r[5][0])))) for r in said])
    print(f'growth said on {len(said)} of {len(every)} intervals, off by {np.median(np.abs(off)):.2f} % at the middle, '
          f'{np.percentile(np.abs(off), 95):.2f} % at 95 of 100')
    ok = True
    for which, name in ((5, 'path as depth'), (4, 'barometer')):
        got = np.array([f for n in a.seqs for f in floors(rows[n], which)]).reshape(-1, 3)
        if not len(got):
            print(f'{name}: no descent measured')
            ok = False
            continue
        used = got[got[:, 1] <= ACCEPT]
        z = np.abs(got[:, 0] / got[:, 1])
        print(f'{name}: {len(got)} floors, median error {100 * np.median(abs(got[:, 0])):.1f} % of '
              f'height, error/sigma rms {np.sqrt(np.mean(z ** 2)):.2f}')
        for e, s, d in got[np.argsort(-got[:, 2])][:5]:
            print(f'    dive {d:.2f} m: error {100 * e:+.1f} %, sigma {100 * s:.1f} %'
                  + ('  accepted' if s <= ACCEPT else ''))
        ok &= bool(len(used) and (np.abs(used[:, 0]) <= 3 * used[:, 1]).all())
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
