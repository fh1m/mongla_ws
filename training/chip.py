#!/usr/bin/env python3
"""What will this model score on the Hailo-8? The exam of judge.py, on the chip's own arithmetic, with no chip.

    env -u PYTHONPATH PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python ~/hailo-dfc-venv/bin/python \\
        training/chip.py ~/hailo_work/NAME_optimized.har [--per 100]
    training/chip.py --self-test            # any Python

`tools/bench/hailo_compile.sh` leaves the .har beside the .hef. Hailo's compiler can run it two ways: in
floating point, and in the 8 bits the chip works in. Both are scored on the same pictures, so the difference
is what the chip costs, in props missed and boxes made up, not in confidence. Hailo says its 8-bit run
follows the chip's arithmetic without promising every bit; the run on the vehicle has the last word.
"""
import argparse
import datetime
import json
import pathlib
import sys

import cv2
import numpy as np
import yaml

from common import RUNS
from judge import judged, line, score, summary

WAYS = (('float', 'SDK_FP_OPTIMIZED'), ('8 bit', 'SDK_QUANTIZED'))


def fitted(frame, side):
    """The picture in a grey square, RGB, as the vehicle feeds it; and how to get back."""
    h, w = frame.shape[:2]
    k = side / max(h, w)
    nh, nw = round(h * k), round(w * k)
    top, left = (side - nh) // 2, (side - nw) // 2
    out = np.full((side, side, 3), 114, np.uint8)
    out[top:top + nh, left:left + nw] = cv2.resize(frame, (nw, nh))
    return out[..., ::-1], (k, top, left)


def unpacked(y, names, side, back):
    """One picture of the chip's answer, (classes, 5, boxes) of y0 x0 y1 x1 score in shares, as judge.py wants it."""
    k, top, left = back
    out = []
    for c, rows in enumerate(np.asarray(y)):
        for y0, x0, y1, x1, s in rows.T:
            if s > 0.02:
                out.append((names[c], float(s), (np.array([x0, y0, x1, y1]) * side - [left, top, left, top]) / k))
    return out


def examine(infer, names, side, per, batch=8) -> dict:
    """`infer` takes (n, side, side, 3) float32 and gives (n, classes, 5, boxes)."""
    out = {}
    for where, pool in judged(per).items():
        frames = [(p, t, cv2.imread(str(p))) for p, t in pool]
        frames = [f for f in frames if f[2] is not None]
        fed = [fitted(f, side) for _, _, f in frames]
        got = infer(np.stack([x for x, _ in fed]).astype(np.float32), batch)
        answers = iter([unpacked(y, names, side, back) for y, (_, back) in zip(got, fed)])
        out[where] = score(lambda f, a=answers: next(a), [(f, t) for _, t, f in frames])
        print(line(where, out[where]), flush=True)
    return out


def self_test() -> int:
    """A box put through the grey square and the chip's way of writing it comes back where it was."""
    frame = np.zeros((480, 640, 3), np.uint8)
    square, back = fitted(frame, 320)
    x0, y0, x1, y1 = 100, 50, 200, 300
    k, top, left = back
    y = np.zeros((2, 5, 3))
    y[1, :, 0] = [(y0 * k + top) / 320, (x0 * k + left) / 320, (y1 * k + top) / 320, (x1 * k + left) / 320, 0.7]
    (name, s, at), = unpacked(y, ['gate', 'drum'], 320, back)
    good = square.shape == (320, 320, 3) and name == 'drum' and s == 0.7 and np.allclose(at, [x0, y0, x1, y1])
    print('self-test', 'ok' if good else f'FAIL {name} {s} {at}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('har', nargs='?', type=pathlib.Path)
    ap.add_argument('--names', type=pathlib.Path, help='the sidecar with the class names; NAME.yaml beside the .har without it')
    ap.add_argument('--per', type=int, default=100, help='pictures of each set, at most')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.har:
        ap.error('name an optimised .har')
    stem = a.har.name.replace('_optimized.har', '')
    names = yaml.safe_load((a.names or a.har.with_name(f'{stem}.yaml')).read_text())['names']
    names = names if isinstance(names, list) else [names[k] for k in sorted(names)]
    from hailo_sdk_client import ClientRunner, InferenceContext
    runner = ClientRunner(har=str(a.har))
    side = runner.get_hn_dict()['layers'][next(iter(runner.get_hn_dict()['layers']))]['input_shapes'][0][1]
    done = {}
    for way, context in WAYS:
        print(f'{stem}, {way}, {side} px')
        with runner.infer_context(getattr(InferenceContext, context)) as ctx:
            sets = examine(lambda x, b, c=ctx: runner.infer(c, x, batch_size=b), names, side, a.per)
        done[way] = summary(sets)
        with open(RUNS / 'scores.jsonl', 'a') as f:
            f.write(json.dumps(dict(model=f'{stem} in {way}', size=side, per=a.per, at=datetime.datetime.now().isoformat(timespec='seconds'), sets=sets, **done[way])) + '\n')
        print(f'  all: AP {done[way]["ap"]:.3f}, {done[way]["false"]:.2f} false a picture', flush=True)
    print(f'the chip costs {done["float"]["ap"] - done["8 bit"]["ap"]:+.3f} AP and {done["8 bit"]["false"] - done["float"]["false"]:+.2f} false boxes a picture')
    return 0


if __name__ == '__main__':
    sys.exit(main())
