#!/usr/bin/env python3
"""What will this model score on the Hailo-8? The exam of judge.py, on the chip's own arithmetic, with no chip.

    env -u PYTHONPATH PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python ~/hailo-dfc-venv/bin/python \\
        training/chip.py ~/hailo_work/NAME_optimized.har 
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
from judge import against, answers, summary, tell

TOGETHER = 64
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


class Chip:
    """One way of running the model, asked as judge.py asks any other: a picture in, `(name, score, box)` out."""

    def __init__(self, infer, names, side, ahead=()):
        """`ahead`: the pictures' files in the order they will be asked. The emulator builds its whole graph for every call, a minute and more
        by the 400th in 8 bits, so they go in `TOGETHER` at a time."""
        self.infer, self.names, self.size, self.ahead, self.ready = infer, names, side, list(ahead), []

    def __call__(self, frame):
        square, back = fitted(frame, self.size)
        if not self.ready and self.ahead:
            now, self.ahead = self.ahead[:TOGETHER], self.ahead[TOGETHER:]
            some = np.stack([fitted(cv2.imread(str(p)), self.size)[0] for p in now])
            self.ready = list(zip(some, self.infer(some.astype(np.float32))))
        if self.ready:
            asked, y = self.ready.pop(0)
            if not np.array_equal(asked, square):
                raise RuntimeError('the pictures are asked in another order than was said')
        else:
            y = self.infer(square[None].astype(np.float32))[0]
        return unpacked(y, self.names, self.size, back)


def self_test() -> int:
    """A box put through the grey square and the chip's way of writing it comes back where it was."""
    frame = np.zeros((480, 640, 3), np.uint8)
    square, back = fitted(frame, 320)
    x0, y0, x1, y1 = 100, 50, 200, 300
    k, top, left = back
    y = np.zeros((2, 5, 3))
    y[1, :, 0] = [(y0 * k + top) / 320, (x0 * k + left) / 320, (y1 * k + top) / 320, (x1 * k + left) / 320, 0.7]
    (name, s, at), = unpacked(y, ['gate', 'drum'], 320, back)
    seen = Chip(lambda x: np.stack([y] * len(x)), ['gate', 'drum'], 320)(frame)
    import tempfile
    with tempfile.TemporaryDirectory() as d:                                  # asked ahead, each gets its own answer
        two = [f'{d}/{i}.png' for i in range(3)]
        for i, p in enumerate(two):
            cv2.imwrite(p, np.full((480, 640, 3), 40 * i, np.uint8))
        ask = Chip(lambda x: [y * (sq[320 // 2, 320 // 2, 0] == 40) for sq in x], ['gate', 'drum'], 320, two)
        many = [len(ask(cv2.imread(p))) for p in two]
    good = many == [0, 1, 0] and len(seen) == 1 and seen[0][0] == 'drum' and square.shape == (320, 320, 3) and name == 'drum' and s == 0.7 and np.allclose(at, [x0, y0, x1, y1])
    print('self-test', 'ok' if good else f'FAIL {name} {s} {at}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('har', nargs='?', type=pathlib.Path)
    ap.add_argument('--names', type=pathlib.Path, help='the sidecar with the class names; NAME.yaml beside the .har without it')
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
    from exam import load
    asked = [path for pool in load(False)[1].values() for path, *_ in pool]
    ways = []
    for way, context in WAYS:
        with runner.infer_context(getattr(InferenceContext, context)) as ctx:
            row = summary(answers(f'{a.har}#{way}', side, net=Chip(lambda x, c=ctx: runner.infer(c, x, batch_size=4), names, side, asked)))
        tell(row)
        with open(RUNS / 'scores.jsonl', 'a') as f:
            f.write(json.dumps(dict(row, at=datetime.datetime.now().isoformat(timespec='seconds'))) + '\n')
        ways.append(f'{a.har}#{way}')
    print(f'the chip against the float: {against([(ways[1], ways[0])], side)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
