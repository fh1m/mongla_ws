#!/usr/bin/env python3
"""How far a bump flare is found, named and ranged, drawn into real pool pictures.

Each picture gets one flare: 16 mm by 0.8 m, its top 3 to 13 cm over the lens, as the SAUVC run
meets it. Paint fades with the distance toward the water beside it, each channel at its own rate.
The truth is what was drawn. Scored for each distance: found (a flare within 5 px of it), named
right, the range its box gives, and flares found elsewhere. `--self-test` draws none, and a white
pole, and must then find neither.

  tools/studies/flare_reach.py --video FILE.mkv [--fade 1.0] [--frames 40]
"""
import argparse
import math
import pathlib
import sys

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / 'src' / 'arati_vision'))
from arati_vision.detection.flares import FOCAL_BY_WIDTH, NAMES, flares_in  # noqa: E402
from arati_vision.detection.poles import find  # noqa: E402

WIDE_M, TALL_M = 0.016, 0.8
# What a paint gives back of the light on it, B G R, and how fast clear pool water takes it (1/m).
PAINT = {'flare_red': (0.06, 0.06, 0.60), 'flare_yellow': (0.08, 0.60, 0.75), 'flare_blue': (0.55, 0.20, 0.06),
         'white': (0.9, 0.9, 0.9)}
FADE = np.array((0.20, 0.18, 0.50))
WHITE = np.array((215.0, 235.0, 200.0))         # a white pole half a metre off in that footage


def draw(frame, paint, away, x, over, fade, pitch=0.0, lean=0.0):
    """`frame` with a flare `away` m off at column `x`, its top `over` m above the lens."""
    h, w = frame.shape[:2]
    f, fine = FOCAL_BY_WIDTH * w, 8
    top = h / 2 + f * math.tan(pitch) - f * over / away
    foot, half = top + f * TALL_M / away, 0.5 * f * WIDE_M / away
    y = np.arange(h)
    middle = x + lean * (y - h / 2)
    at = (np.arange(w * fine) + 0.5) / fine
    out = frame.astype(np.float32)
    left = np.exp(-FADE * fade * away)
    for r in range(max(0, int(top)), min(h, int(foot) + 1)):
        part = min(r + 1, foot) - max(r, top)
        lo, hi = max(0, int(middle[r] - half) - 1), min(w, int(middle[r] + half) + 2)
        cover = (np.abs(at[lo * fine:hi * fine] - middle[r]) <= half).reshape(-1, fine).mean(1) * part
        paint_seen = np.array(PAINT[paint]) * WHITE * left + out[r, lo:hi] * (1 - left)
        out[r, lo:hi] += cover[:, None] * (paint_seen - out[r, lo:hi])
    out = cv2.GaussianBlur(out, (0, 0), 0.7)
    ok, jpg = cv2.imencode('.jpg', np.clip(out, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 80])
    return cv2.imdecode(jpg, 1)


def pictures(path, count):
    cap = cv2.VideoCapture(path)
    last = cap.get(cv2.CAP_PROP_FRAME_COUNT) - 5
    out = []
    for k in np.linspace(0, last, count):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(k))
        ok, f = cap.read()
        if ok:
            out.append(cv2.resize(f, (640, 480), interpolation=cv2.INTER_AREA) if f.shape[1] != 640 else f)
    return out


def run(frames, paints, distances, fade, seed=0):
    """Per distance: (found, named right, ranges over truth, others found) over the pictures,
    each with the poles it already has."""
    rows = {}
    for d in distances:
        rng, hits, named, ratio, others = np.random.default_rng(seed), 0, 0, [], 0
        for k, (f, own) in enumerate(frames):
            paint, x = paints[k % len(paints)], rng.uniform(80, 560)
            while any(abs(x - (p.top[0] + p.foot[0]) / 2) < 30 for p in own):
                x = rng.uniform(80, 560)
            got = flares_in(draw(f, paint, d, x, rng.uniform(0.03, 0.13), fade, lean=rng.uniform(-0.05, 0.05)),
                            set(NAMES))
            near = [g for g in got if abs(g.cx - x) <= 8]
            others += len([g for g in got if min([abs(g.cx - x)] + [abs(g.cx - (p.top[0] + p.foot[0]) / 2) for p in own]) > 8])
            hits += bool(near)
            if near:
                named += near[0].class_name == paint
                ratio.append(FOCAL_BY_WIDTH * 640 * WIDE_M / near[0].width / d)
        rows[d] = hits / len(frames), named / max(hits, 1), ratio, others / len(frames)
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--video', required=True, help='pool footage, level, from the side')
    ap.add_argument('--frames', type=int, default=40)
    ap.add_argument('--fade', type=float, default=1.0, help='times the water of a clear pool')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    cv2.setNumThreads(2)
    frames = [(f, find(f)) for f in pictures(a.video, a.frames)]
    if a.self_test:
        white = run(frames, ['white'], (2.0,), a.fade)[2.0]
        red = run(frames, ['flare_red'], (2.0,), a.fade)[2.0]
        print(f'white called a flare {white[0]:.0%}, red {red[0]:.0%}')
        ok = white[0] <= 0.2 and red[0] >= 0.8
        print('self-test', 'PASS' if ok else 'FAIL')
        return 0 if ok else 1
    print('paint         away  found  named right  range read / true (5, 50, 95 %)   others a picture')
    for paint in NAMES:
        for d, (found, named, ratio, others) in run(frames, [paint], (0.7, 1.0, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6), a.fade).items():
            r = np.percentile(ratio, (5, 50, 95)) if ratio else [math.nan] * 3
            print(f'{paint:13s} {d:3.1f} {found:6.0%} {named:8.0%}      {r[0]:.2f} {r[1]:.2f} {r[2]:.2f}{others:22.2f}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
