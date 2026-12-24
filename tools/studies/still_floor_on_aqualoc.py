#!/usr/bin/env python3
"""The floor reading and the dive, scored on real sea floor (measured-bars 164).

`flow/still_floor.py` (the hull's speed) and `flow/dive_depth.py` (how deep the floor is) run on AQUALOC's
harbour sequences just as the node runs them: every picture levelled and turned to one heading, the depth
from the sequence's own barometer. Nobody here chose that floor, that light or that camera.

    python3 tools/studies/still_floor_on_aqualoc.py --root ~/arati_data/datasets/aqualoc/harbor
    python3 tools/studies/still_floor_on_aqualoc.py --root ... --seqs 3        # the longest descent
    python3 tools/studies/still_floor_on_aqualoc.py --root ... --self-test     # broken on purpose: must fail

The truth is a camera path from COLMAP that neither saw, and the height the tracks of each interval
triangulate to on it. The dataset has no attitude of its own, so the path's is used, filled in between its
poses by the gyro.

Rule: the speed is right within 1 cm/s at the middle and 3 at 95 of 100, its scale within 3 %; at least one
descent gives a floor the node would use, and none it would use is off by over 3 sigma (its own, and the floor's unevenness there). Exit 1 otherwise.
"""
from __future__ import annotations

import argparse
import math
import multiprocessing as mp
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2] / 'src' / 'arati_vision')]

import aqualoc_replay as aqualoc                                   # noqa: E402
from arati_vision.flow.dive_depth import DiveDepth                  # noqa: E402
from arati_vision.flow.flow_features import detect_corners           # noqa: E402
from arati_vision.flow.pinhole import Pinhole                       # noqa: E402
from arati_vision.flow.still_floor import WIDE, StillFloor          # noqa: E402
from synthetic_floor import track                                  # noqa: E402

STEP = 5                        # pictures between two poses of the path
ACCEPT = 0.10                   # flow_dive.DIVE_SIGMA_FRAC
EVEN_S = 0.15                   # flow_dive.EVEN_S


def _down(p, deep):
    """Which way is down in the path's world: the way its depth sensor reads more. The mean of the
    accelerometer is 0.5 to 2.1 degrees off it, 4 cm in every metre the hull goes sideways."""
    way = np.linalg.lstsq(np.c_[p, np.ones(len(p))], deep, rcond=None)[0][:3]
    return way / np.linalg.norm(way)


def _true_height(r0, r1, R0, R1, base, down):
    if np.linalg.norm(base - down * (base @ down)) < .03:
        return np.nan                                              # too little parallax
    v0, v1 = (np.c_[r, np.ones(len(r))] @ R.T for r, R in ((r0, R0), (r1, R1)))
    c = np.cross(v0, v1)
    far = np.einsum('ij,ij->i', np.cross(base, v1), c) / np.einsum('ij,ij->i', c, c)
    keep = (far > .2) & (far < 8)
    return np.median((v0 * far[:, None])[keep] @ down) if keep.sum() > 15 else np.nan


def replay(args):
    """One sequence -> speeds (height, true x, y, read x, y) and floors (height, error, sigma, how uneven)."""
    root, n, broken, poses = args
    cv2.setNumThreads(1)
    seq = aqualoc.load_sequence(Path(root), n)
    t, p, R = aqualoc.gt_track(seq)
    good = (seq['depth'] > .5) & (seq['depth'] < 12)               # the file has -266 m outliers
    when, deep = seq['depth_t'][good], seq['depth'][good]

    def deep_at(at):
        near = np.abs(when - at) <= EVEN_S
        return float(deep[near].mean() if near.any() else np.interp(at, when, deep)) * (1.3 if broken else 1.0)
    baro = np.interp(t, when, deep)
    down = _down(p, baro)
    fx, fy, cx, cy = seq['K']
    K, D = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]), seq['dist'].reshape(4, 1)
    idx, Ric = seq['gt'][:, 0].astype(int), seq['T_imu_cam'][:3, :3]

    def rays(px):
        return cv2.fisheye.undistortPoints(np.asarray(px, float).reshape(-1, 1, 2), K, D).reshape(-1, 2)
    lens = Pinhole(lambda px: rays(px) * [fx, fy] + [cx, cy], (fx, fy), (cx, cy), WIDE)
    aside = np.eye(3)[int(np.argmin(np.abs(down)))]
    x = aside - down * (aside @ down)
    x /= np.linalg.norm(x)
    flat = np.stack([x, np.cross(down, x), down])                  # the path's world to one with z down
    still = dive = typed = None
    speeds, floors, under, best = [], [], [], math.inf
    # The part of the sequence whose depth changes most.
    first = max(range(0, max(1, len(idx) - poses), 10), key=lambda q: np.ptp(np.convolve(baro[q:q + poses], np.ones(9) / 9, 'valid')))
    for j in range(first, min(first + poses, len(idx)) - 1):
        if idx[j + 1] - idx[j] != STEP:
            still = None
            continue
        run = [cv2.imread(str(seq['img_path'][idx[j] + k]), 0) for k in range(STEP + 1)]
        at = [seq['img_t'][idx[j] + k] for k in range(STEP + 1)]
        turn = [np.eye(3)]
        for k in range(STEP):
            q = (seq['imu_t'] >= at[k]) & (seq['imu_t'] < at[k + 1])
            turn.append(turn[-1] @ cv2.Rodrigues(Ric.T @ seq['gyro'][q].mean(0) * (at[k + 1] - at[k]))[0])
        miss = cv2.Rodrigues(turn[-1].T @ R[j].T @ R[j + 1])[0].ravel()
        base, h, a = p[j + 1] - p[j], np.nan, detect_corners(run[0])
        if a is not None:
            b, ok = track(run, a)
            ok = ok.reshape(-1).astype(bool)
            if ok.sum() >= 20:
                h = _true_height(rays(a[ok]), rays(b[ok]), R[j], R[j + 1], base, down)
        for k in range(STEP):
            if still is None:
                small = lens.take(run[k])
                if not np.isfinite(h):
                    break
                still, dive, best = StillFloor(lens.k), DiveDepth(lens.k), math.inf
            small, m = lens.take(run[k]), flat @ R[j] @ turn[k] @ cv2.Rodrigues(miss * k / STEP)[0]
            yaw = math.atan2(m[1, 0], m[0, 0])
            c, s = math.cos(yaw), math.sin(yaw)
            to, d = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.]]) @ m, deep_at(at[k])
            if typed is None or abs(typed - d - h) > .1 * h:
                typed = h + d                      # as the node: the floor it knows, steady until it is well off
            still.add(small, at[k], to, yaw, max(typed - d, .2))
            dive.add(small, at[k], to, yaw, d)
            got = still.sure()
            if got is None:
                continue
            mid = (got.t0 + got.t) / 2
            dive.went(mid, got.x, got.y, yaw, deep_at(mid))
            u = int(np.searchsorted(t, mid)) - 1
            if np.isfinite(h) and 0 <= u < len(t) - 1:
                v = flat @ (p[u + 1] - p[u]) / (t[u + 1] - t[u])
                speeds.append((h, -(c * v[0] + s * v[1]) / h, -(-s * v[0] + c * v[1]) / h, got.x, got.y))
            if np.isfinite(h) and k == 0:
                under.append((dive._gone, h + deep_at(at[0])))
            floor = dive.floor()
            if floor is not None and np.isfinite(h) and floor.sigma_m <= ACCEPT * h and floor.sigma_m < .9 * best:
                best = floor.sigma_m                       # as the node: only a surer one replaces it
                # Junk lies on that floor, up to half a metre high: what it is within a height of here.
                near = [z for gone, z in under if dive._gone - gone < 1.0]
                uneven = np.std(near) if len(near) >= 4 else np.nan        # one interval's truth is one object's
                floors.append((h, floor.depth_m - deep_at(at[0]) / (1.3 if broken else 1) - h, floor.sigma_m, uneven, n))
    print(f'sequence {n}: {len(speeds)} speeds, went from {baro[first:first + poses].min():.2f} to {baro[first:first + poses].max():.2f} m', flush=True)
    return np.array(speeds).reshape(-1, 5), np.array(floors).reshape(-1, 5)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--root', required=True)
    ap.add_argument('--seqs', type=int, nargs='+', default=list(range(1, 8)))
    ap.add_argument('--self-test', action='store_true', help='the depth sensor reads 30 %% too much: PASS when the rule sees it')
    ap.add_argument('--poses', type=int, default=200, help='of each sequence, a quarter of a second apart')
    ap.add_argument('--jobs', type=int, default=7)
    a = ap.parse_args()
    with mp.get_context('fork').Pool(min(a.jobs, len(a.seqs))) as pool:
        got = pool.map(replay, [(a.root, n, a.self_test, a.poses) for n in a.seqs], chunksize=1)
    v = np.concatenate([one[0] for one in got])
    off = 100 * v[:, 0] * np.hypot(*(v[:, 3:5] - v[:, 1:3]).T)
    scale = float((v[:, 3:5] * v[:, 1:3]).sum() / (v[:, 1:3] ** 2).sum())
    print(f'speed: {len(v)} readings, off by {np.median(off):.2f} cm/s at the middle, {np.percentile(off, 95):.2f} at 95 of 100, scale {scale:.3f}')
    f = np.concatenate([one[1] for one in got])
    for h, e, s, uneven, n in f:
        print(f'  sequence {n:.0f}: floor {h:.2f} m below, off by {100 * e / h:+.1f} %, sigma {100 * s / h:.1f} %, '
              + (f'the floor there uneven by {100 * uneven / h:.1f} %' if np.isfinite(uneven) else 'not judged: the path tells too little there'))
    f = f[np.isfinite(f[:, 3])]
    ok = (np.median(off) <= 1.0 and np.percentile(off, 95) <= 3.0 and abs(scale - 1) <= .03
          and len(f) > 0 and bool((np.abs(f[:, 1]) <= 3 * np.hypot(f[:, 2], f[:, 3])).all()))
    print('PASS' if ok != a.self_test else 'FAIL')
    return 0 if ok != a.self_test else 1


if __name__ == '__main__':
    sys.exit(main())
