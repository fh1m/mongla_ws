#!/usr/bin/env python3
"""Does the flow node call sensor noise sunlight, and what does that cost? Real clips, less light.

Each clip looks down. Its frames are used as filmed and again with less light and more noise, as a
sensor turned up in a dark pool gives. Two questions, both through the shipped functions:

  verdict   is a frame called sunny? The truth is the first rule (a 9x9 top-hat over 0.07 on the
            untouched frame), which was set on this kind of footage and is wrong only in noise.
            Frames near that line (0.055 to 0.09) count as filmed but not once noise is added.
  tracks    does the tracker still answer over 0.12 s, and with the shift it measured on the
            untouched frames? Wrong is over 20 % and over 3 px.

Every number is printed for the first rule and the shipped one, so a run shows the difference.
The reference comes from the same tracker, so light that fools it on clean frames is not seen.

    python3 tools/studies/sun_or_noise.py --every 2 CLIP [CLIP ...]
"""
from __future__ import annotations

import argparse
import math
import pathlib
import sys

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / 'src' / 'arati_vision'))

from arati_vision.flow.flow_constants import _LK_PARAMS  # noqa: E402
from arati_vision.flow.flow_features import (  # noqa: E402
    CAUSTIC_NCC_MIN, CAUSTIC_TOPHAT_MAX, ChainedTracks, caustic_score, detect_corners,
    patch_ncc_median, suppress_caustics)
from arati_vision.flow.flow_math import solve_planar_motion  # noqa: E402

W, H, FB_PX, MIN_TRACKS = 640, 360, 2.0, 20
DIM = ((1.0, 0.0), (0.7, 4.0), (0.5, 8.0), (0.3, 6.0), (0.3, 12.0))     # light, noise added
FIRST_LINE = 0.07


def first_score(gray) -> float:
    g = gray.astype(np.float32)
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    return float(cv2.morphologyEx(g, cv2.MORPH_TOPHAT, ker).mean()) / max(float(g.mean()), 1.0)


RULES = {'first rule': lambda f: first_score(f) > FIRST_LINE,
         'shipped': lambda f: caustic_score(f) > CAUSTIC_TOPHAT_MAX}


def windows(path: str, every_s: float):
    """Runs of five frames, a thirtieth of a second apart, every `every_s`."""
    cap = cv2.VideoCapture(path)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    hop, step, run, i = max(1, round(fps / 30)), max(6, int(fps * every_s)), [], 0
    while cap.grab():
        at = i % step
        if at <= 4 * hop and at % hop == 0:
            ok, frame = cap.retrieve()
            if ok:
                run.append(cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (W, H),
                                      interpolation=cv2.INTER_AREA))
            if len(run) == 5:
                yield run
                run = []
        i += 1


def shift(frames, sunny: bool):
    """The floor's shift over the run, px, as the board's path measures it, or None."""
    if sunny:
        frames = [suppress_caustics(f) for f in frames]
    points = detect_corners(frames[0], want=80)
    if points is None or len(points) < MIN_TRACKS:
        return None
    tracks = ChainedTracks(frames[0], points, 0.0)
    for f in frames[1:]:
        tracks.step(f, _LK_PARAMS, FB_PX)
    a, b, status = tracks.pairs()
    keep = status.reshape(-1).astype(bool)
    if keep.sum() < MIN_TRACKS or (sunny and patch_ncc_median(
            frames[0], frames[-1], a.reshape(-1, 2)[keep], b.reshape(-1, 2)[keep]) < CAUSTIC_NCC_MIN):
        return None
    m = solve_planar_motion(a, b, status, 0.12, cx=(W - 1) / 2, cy=(H - 1) / 2)
    return (m.dx_px, m.dy_px) if m.ok else None


def study(path: str, every_s: float) -> dict:
    rng, out = np.random.default_rng(0), {}
    for run in windows(path, every_s):
        filmed = first_score(run[0])
        truth, near = filmed > FIRST_LINE, 0.055 < filmed < 0.09
        ref = shift(run, truth)
        for light, noise in DIM:
            seen = run if noise == 0 else [np.clip(np.round(f * light + rng.normal(0, noise, f.shape)),
                                                   0, 255).astype(np.uint8) for f in run]
            for rule, sunny in RULES.items():
                n = out.setdefault((light, noise, rule), dict.fromkeys(
                    ('shade', 'false', 'sun', 'missed', 'runs', 'answered', 'wrong'), 0))
                call = sunny(seen[0])
                if noise == 0 or not near:
                    n['sun' if truth else 'shade'] += 1
                    n['missed' if truth else 'false'] += call != truth
                if ref is not None:
                    got = shift(seen, call)
                    n['runs'] += 1
                    n['answered'] += got is not None
                    n['wrong'] += got is not None and math.dist(got, ref) > max(3.0, 0.2 * math.hypot(*ref))
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('clips', nargs='+')
    ap.add_argument('--every', type=float, default=2.0, help='seconds between runs')
    a = ap.parse_args()
    total = {}
    for path in a.clips:
        for key, n in study(path, a.every).items():
            t = total.setdefault(key, dict.fromkeys(n, 0))
            for k, v in n.items():
                t[k] += v
    if not total:
        print('no frames read')
        return 1
    for (light, noise, rule), n in total.items():
        def share(part, whole):
            return f'{100 * n[part] / n[whole]:5.1f} % of {n[whole]:<4}' if n[whole] else '    -        '
        print(f'light {light} noise {noise:4.0f}  {rule:10}  shade called sun {share("false", "shade")}  '
              f'sun missed {share("missed", "sun")}  answered {share("answered", "runs")}  wrong {share("wrong", "runs")}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
