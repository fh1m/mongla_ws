#!/usr/bin/env python3
"""What decoding the flow camera's JPEG to one channel saves, on real frames.

Optical flow reads intensity only. The colour path decodes each JPEG to BGR
and flow converts it to grey; the mono path (`dwn_detect:=false`) asks the
JPEG decoder for grey. This times both on the same frames and checks they
are the same picture.

    python3 tools/bench/mono_decode_cost.py CLIP.mp4 [--frames 300]
    python3 tools/bench/mono_decode_cost.py --self-test

Bar, written before the first run: the mono decode takes under 70 % of the
colour decode plus conversion, and no pixel differs by more than 2 grey
levels. A run on the dev box gives the ratio; the milliseconds that matter
are the ones taken on Kutum.
"""
import argparse
import sys
import time

import cv2
import numpy as np

SIZE = (640, 360)          # the downward profile's frame
RATIO_BAR, LEVELS_BAR = 0.70, 2


def colour_path(jpg):
    return cv2.cvtColor(cv2.imdecode(jpg, cv2.IMREAD_COLOR), cv2.COLOR_BGR2GRAY)


def mono_path(jpg):
    return cv2.imdecode(jpg, cv2.IMREAD_GRAYSCALE)


def measure(jpgs, rounds=5):
    """(colour ms, mono ms, worst pixel difference), each the best of `rounds`."""
    def best(fn):
        times = []
        for _ in range(rounds):
            t0 = time.perf_counter()
            for j in jpgs:
                fn(j)
            times.append((time.perf_counter() - t0) / len(jpgs) * 1e3)
        return min(times)
    worst = max(int(np.abs(colour_path(j).astype(int) - mono_path(j).astype(int)).max())
                for j in jpgs)
    return best(colour_path), best(mono_path), worst


def frames_of(path, n):
    cap = cv2.VideoCapture(path)
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or n
    out = []
    for i in np.linspace(0, max(total - 1, 0), n).astype(int):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(i))
        ok, frame = cap.read()
        if ok:
            # A mono sensor's JPEG has flat chroma: encode the grey picture.
            grey = cv2.cvtColor(cv2.resize(frame, SIZE), cv2.COLOR_BGR2GRAY)
            out.append(cv2.imencode('.jpg', grey, [cv2.IMWRITE_JPEG_QUALITY, 85])[1])
    return out


def self_test():
    """The comparison must be able to fail: a wrong picture is caught."""
    rng = np.random.default_rng(0)
    img = cv2.GaussianBlur(rng.integers(0, 255, SIZE[::-1], np.uint8), (0, 0), 3)
    jpg = cv2.imencode('.jpg', img)[1]
    _c, _m, worst = measure([jpg], rounds=1)
    assert worst <= LEVELS_BAR, worst
    shifted = cv2.imencode('.jpg', np.roll(img, 3, axis=1))[1]
    diff = np.abs(colour_path(jpg).astype(int) - mono_path(shifted).astype(int)).max()
    assert diff > LEVELS_BAR, 'a 3 px shift went unseen'
    print('self-test ok')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('clip', nargs='?')
    ap.add_argument('--frames', type=int, default=300)
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    if args.self_test:
        return self_test()
    if not args.clip:
        ap.error('a clip, or --self-test')
    jpgs = frames_of(args.clip, args.frames)
    if not jpgs:
        sys.exit(f'ERROR: no frame read from {args.clip}')
    colour, mono, worst = measure(jpgs)
    ratio = mono / colour
    print(f'frames {len(jpgs)}  colour+convert {colour:.3f} ms  mono {mono:.3f} ms  '
          f'ratio {ratio:.2f}  worst difference {worst} levels')
    ok = ratio < RATIO_BAR and worst <= LEVELS_BAR
    print('ok' if ok else f'FAIL: bar is ratio < {RATIO_BAR} and <= {LEVELS_BAR} levels')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
