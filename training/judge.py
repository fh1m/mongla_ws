#!/usr/bin/env python3
"""Score any detector on the same real pictures: ours or another team's, .pt or .onnx.

    training/judge.py runs/v8n/weights/best.pt other_team.onnx
    training/judge.py --self-test           # a perfect model scores 1, a blind one 0
    training/judge.py --table               # every score so far, best first

What counts is `sets.yaml`: pools no model of ours has seen. For each kind of prop it gives AP50,
the share found at the bar with how many false boxes come along, and whether the colour was right.
A flare is thin, and teams box it with or without its foot, so its overlap is taken over the smaller
box. Every score is a line of `scores.jsonl`, which the monitor shows.

Only load a .pt you trained: it can run code when it is opened. Another team's model comes as .onnx.
"""
import argparse
import datetime
import json
import pathlib
import random
import re
import sys

import cv2
import numpy as np
import yaml

from common import DATA, HERE, KINDS, RUNS, boxes, coarse, colour, label_of, orange, pictures

BAR, OVERLAP = 0.25, 0.5


class Onnx:
    """A YOLO export: raw boxes (1, 4 + classes, n), or finished ones (1, n, 6)."""

    def __init__(self, path, threads=0):
        import ast
        import onnxruntime
        o = onnxruntime.SessionOptions()
        o.intra_op_num_threads = threads
        self.run = onnxruntime.InferenceSession(str(path), o, providers=['CPUExecutionProvider'])
        self.names = ast.literal_eval(self.run.get_modelmeta().custom_metadata_map['names'])
        self.size = int(self.run.get_inputs()[0].shape[2])

    def __call__(self, frame):
        h, w = frame.shape[:2]
        k = self.size / max(h, w)
        nh, nw = round(h * k), round(w * k)
        x = np.full((self.size, self.size, 3), 114, np.uint8)
        top, left = (self.size - nh) // 2, (self.size - nw) // 2
        x[top:top + nh, left:left + nw] = cv2.resize(frame, (nw, nh))
        x = x[..., ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.run.run(None, {self.run.get_inputs()[0].name: x})[0][0]
        if out.shape[-1] == 6:
            at, score, what = out[:, :4], out[:, 4], out[:, 5].astype(int)
            if np.abs(at).max(initial=0.0) < 2.0:        # shares of the picture, not pixels of it
                at = at * self.size
        else:
            out = out.T
            score, what = out[:, 4:].max(1), out[:, 4:].argmax(1)
            keep = score > 0.02
            c, score, what = out[keep, :4], score[keep], what[keep]
            at = np.concatenate([c[:, :2] - c[:, 2:] / 2, c[:, :2] + c[:, 2:] / 2], 1)
            if len(at):
                keep = np.array(cv2.dnn.NMSBoxesBatched(
                    np.c_[at[:, :2], at[:, 2:] - at[:, :2]].tolist(), score.tolist(), what.tolist(), 0.02, 0.6)).ravel()
                at, score, what = at[keep], score[keep], what[keep]
        at = (at - [left, top, left, top]) / k
        return [(self.names[int(c)], float(s), b) for c, s, b in zip(what, score, at) if s > 0.02]


class Torch:
    def __init__(self, path, size):
        from ultralytics import YOLO
        self.net, self.size = YOLO(str(path)), size
        self.names = self.net.names

    def __call__(self, frame):
        return self.many([frame])[0]

    def many(self, frames) -> list:
        out = [r.boxes for r in self.net.predict(frames, conf=0.02, imgsz=self.size, verbose=False)]
        return [[(self.names[int(c)], float(s), b) for c, s, b in zip(r.cls.cpu(), r.conf.cpu(), r.xyxy.cpu().numpy())] for r in out]


def exam_pictures(s) -> list:
    from library_root import library
    root = DATA / s['at'] if 'at' in s else library(*s['library'].split('/'))
    return [p for w in s.get('within', ['.']) for p in pictures(pathlib.Path(root) / w)
            if not any(re.search(q, p.name) for q in s.get('without', []))]


def judged(per=300) -> dict:
    """name: [(picture, [(class name, box in shares)])], the same ones every time."""
    out = {}
    for name, s in yaml.safe_load((HERE / 'sets.yaml').read_text())['judged'].items():
        found = [p for p in exam_pictures(s) if not s['names'] or label_of(p).exists()]
        random.Random(1).shuffle(found)
        out[name] = [(p, [(s['names'][c], b) for c, *b in boxes(label_of(p)) if c < len(s['names']) and s['names'][c]])
                     for p in found[:per]]
    return out


def overlap(a, b, thin):
    wide = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    size = [(x[2] - x[0]) * (x[3] - x[1]) for x in (a, b)]
    if not thin:
        return wide / max(sum(size) - wide, 1e-9)
    tall = max(0.0, min(a[3], b[3]) - max(a[1], b[1])) / max(a[3] - a[1], b[3] - b[1], 1e-9)
    return min(tall, wide / max(min(size), 1e-9))


def average_precision(marks, truths) -> float:
    if not truths:
        return float('nan')
    good = np.cumsum([ok for _, ok in sorted(marks, reverse=True)])
    precise = np.maximum.accumulate((good / np.arange(1, len(good) + 1))[::-1])[::-1] if len(good) else np.zeros(0)
    return float(np.interp(np.linspace(0, 1, 101), good / truths, precise, right=0.0).mean()) if len(good) else 0.0


def score(model, pool) -> dict:
    """What `model` (frame -> [(class name, score, box in pixels)]) finds of one set."""
    marks, truths = {k: [] for k in KINDS}, dict.fromkeys(KINDS, 0)
    found, false, right, named = dict.fromkeys(KINDS, 0), dict.fromkeys(KINDS, 0), 0, 0
    flares, told = 0, 0                              # the orange flare is to be kept clear of, the others touched
    seen = 0
    for path, truth in pool:
        frame = cv2.imread(str(path)) if not isinstance(path, np.ndarray) else path
        if frame is None:
            continue
        seen += 1
        size = np.array([frame.shape[1], frame.shape[0]] * 2)
        got = sorted(model(frame), key=lambda g: -g[1])
        got = [(n if coarse(n) or not orange(n) else 'flare_orange', s, b) for n, s, b in got]
        for kind in KINDS:
            left = [(n, np.array(b) * size) for n, b in truth if coarse(n) == kind]
            truths[kind] += len(left)
            for name, s, at in (g for g in got if coarse(g[0]) == kind):
                near = [overlap(at, b, kind == 'flare') for _, b in left]
                k = int(np.argmax(near)) if near else -1
                ok = k >= 0 and near[k] >= OVERLAP
                marks[kind].append((s, ok))
                if s >= BAR:
                    found[kind] += ok
                    false[kind] += not ok
                if ok:
                    is_, _ = left.pop(k)
                    if s >= BAR and kind == 'flare':
                        flares, told = flares + 1, told + (orange(is_) == orange(name))
                    if s >= BAR and colour(is_) and colour(name):
                        named, right = named + 1, right + (colour(is_) == colour(name))
    return dict(pictures=seen, colour=right / named if named else None, coloured=named, told=told / flares if flares else None, flares=flares, kinds={
        k: dict(truths=truths[k], ap=average_precision(marks[k], truths[k]), found=found[k] / truths[k] if truths[k] else None,
                false=false[k] / max(seen, 1)) for k in KINDS})


def line(where, got) -> str:
    cells = [f'{k} AP {v["ap"]:.2f} found {v["found"]:.0%} false {v["false"]:.2f}' if v['truths'] else f'{k} false {v["false"]:.2f}'
             for k, v in got['kinds'].items()]
    return f'  {where:16s} {got["pictures"]:4d}  ' + ' | '.join(cells) + (f' | colour {got["colour"]:.0%} of {got["coloured"]}' if got['coloured'] else '') + (f' | orange told {got["told"]:.0%}' if got['flares'] else '')


def summary(sets) -> dict:
    """The mean AP over every kind of every set that has it, and the false boxes a picture."""
    ap = [v['ap'] for s in sets.values() for v in s['kinds'].values() if v['truths']]
    return dict(ap=float(np.mean(ap)), false=float(np.mean([sum(v['false'] for v in s['kinds'].values()) for s in sets.values()])))


def self_test() -> int:
    truth = [('flare_red', (0.4, 0.2, 0.42, 0.8)), ('gate', (0.1, 0.1, 0.5, 0.6)), ('drum_blue', (0.6, 0.6, 0.8, 0.8))]
    pool = [(np.zeros((480, 640, 3), np.uint8), truth)] * 4
    size = np.array([640, 480] * 2)
    perfect = score(lambda f: [(n, 0.9, np.array(b) * size) for n, b in truth], pool)
    blind = score(lambda f: [], pool)
    wrong = score(lambda f: [(n.replace('red', 'blue'), 0.9, np.array(b) * size + 200) for n, b in truth], pool)
    dyed = score(lambda f: [(n.replace('red', 'yellow'), 0.9, np.array(b) * size) for n, b in truth], pool)
    good = (all(v['ap'] == 1.0 and v['false'] == 0 for v in perfect['kinds'].values()) and perfect['colour'] == 1.0
            and all(v['ap'] == 0.0 for v in blind['kinds'].values())
            and all(v['ap'] == 0.0 and v['false'] == 1 for v in wrong['kinds'].values()) and dyed['colour'] == 0.5)
    print('self-test', 'ok' if good else 'FAIL')
    return 0 if good else 1


def table() -> None:
    rows = [json.loads(r) for r in (RUNS / 'scores.jsonl').read_text().splitlines()]
    for r in sorted({r['model']: r for r in rows}.values(), key=lambda r: -r['ap']):
        print(f'{r["ap"]:.3f} AP  {r["false"]:.2f} false a picture  {r["model"]}')


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='*')
    ap.add_argument('--size', type=int, default=640, help='the input a .pt is run at')
    ap.add_argument('--per', type=int, default=300, help='pictures of each set, at most')
    ap.add_argument('--table', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if a.table:
        table()
        return 0
    if not a.models:
        ap.error('name a model')
    RUNS.mkdir(parents=True, exist_ok=True)
    pools = judged(a.per)
    for m in a.models:
        net = Onnx(m) if m.endswith('.onnx') else Torch(m, a.size)
        sets = {}
        print(f'{m}  {net.size} px')
        for where, pool in pools.items():
            sets[where] = score(net, pool)
            print(line(where, sets[where]), flush=True)
        row = dict(model=m, size=net.size, at=datetime.datetime.now().isoformat(timespec='seconds'), sets=sets, **summary(sets))
        with open(RUNS / 'scores.jsonl', 'a') as f:
            f.write(json.dumps(row) + '\n')
        print(f'  all: AP {row["ap"]:.3f}, {row["false"]:.2f} false a picture', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
