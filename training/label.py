#!/usr/bin/env python3
"""Label a film by itself, and leave a person only what it is unsure of.

    training/label.py pool.mkv --model best.pt [--model other_team.onnx] --out ~/arati_data/datasets/labelled/today
    training/review.py ~/arati_data/datasets/labelled/today        # look, click, done
    training/label.py --self-test

A detector alone labels a film badly where it matters: it misses the hard pictures and is wrong with
confidence in a few. But a prop stands still and the hull swims past it, so one prop is in hundreds of
pictures running, and what is true in one is true in the next. So:

1. every detector looks at every picture, down to a low score;
2. how the picture moved between two frames is measured, and boxes are followed through it into tracks;
3. a track is believed when enough of its pictures were seen and some of them surely. Its class is the
   vote of all of them, and the pictures between two sightings get a box as well;
4. a picture holding something half-believed is left out, not written with a prop missing: a prop
   without a box teaches that it is background;
5. near-copies are left out.

`tracks.json` keeps every track with its evidence, least sure first, for `review.py`.
"""
import argparse
import collections
import json
import pathlib
import sys

import cv2
import numpy as np

from common import colour, pictures
from pack import Seen, fingerprint
from pool_holdout import coarse

LOW = 0.08           # what a detector says below this is not heard
SURE = 0.45          # a track's best sightings must average this
SEEN = 0.35          # share of a track's pictures some detector saw it in
SHORT = 4            # sightings; one or two in a row is a glint
GAP = 12             # pictures a prop may go unseen between two sightings


def frames_of(source, rate):
    """(index, picture) of a film at `rate` a second, or of a folder of pictures in name order."""
    source = pathlib.Path(source)
    if source.is_dir():
        for k, p in enumerate(sorted(pictures(source), key=lambda p: (len(p.name), p.name))):
            yield k, cv2.imread(str(p)), p
        return
    film = cv2.VideoCapture(str(source))
    step = max(1, round((film.get(cv2.CAP_PROP_FPS) or 30.0) / rate))
    k = 0
    while film.grab():
        if k % step == 0:
            ok, frame = film.retrieve()
            if ok:
                yield k, frame, None
        k += 1


def moved(was, now):
    """The 2 by 3 that takes a point of the last picture to this one; None when it cannot be told."""
    at = cv2.goodFeaturesToTrack(was, 300, 0.005, 6)
    if at is None or len(at) < 12:
        return None
    to, ok, _ = cv2.calcOpticalFlowPyrLK(was, now, at, None, winSize=(21, 21), maxLevel=4)
    good = ok.ravel() == 1
    if good.sum() < 12:
        return None
    m, kept = cv2.estimateAffinePartial2D(at[good], to[good], ransacReprojThreshold=2.0)
    return m if m is not None and kept.mean() > 0.4 else None


def carried(box, m):
    x0, y0, x1, y1 = box
    p = np.array([[x0, y0, 1], [x1, y0, 1], [x1, y1, 1], [x0, y1, 1]], float) @ m.T
    return np.array([*p.min(0), *p.max(0)])


def alike(a, b) -> float:
    """How much two boxes are one thing: overlap, forgiving across a pole a few pixels wide."""
    wide = max(x[2] - x[0] for x in (a, b))
    ease = max(0.0, 0.35 * max(x[3] - x[1] for x in (a, b)) - wide) / 2
    a, b = (np.array([x[0] - ease, x[1], x[2] + ease, x[3]]) for x in (a, b))
    inter = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    return inter / max((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter, 1e-9)


def agreed(per_model, classes) -> list:
    """One list of (kind, {class: score}, box, how many detectors) from every detector's own."""
    out = []
    for got in per_model:
        for name, s, box in sorted(got, key=lambda g: -g[1]):
            kind = coarse(name) or ('ball' if 'ball' in name.lower() else None)
            if kind is None or s < LOW:
                continue
            c = colour(name)
            full = {'flare': 'flare_', 'drum': 'drum_'}.get(kind)
            full = kind if full is None else full + c if c else kind
            same = next((o for o in out if o[0] == kind and alike(o[2], box) > 0.5), None)
            if same:
                same[1][full] = same[1].get(full, 0.0) + s
                same[2][:] = (same[2] * same[3] + box) / (same[3] + 1)
                same[3] += 1
            else:
                out.append([kind, {full: s}, np.array(box, float), 1])
    return out


class Track:
    def __init__(self, number, k, kind, votes, box):
        self.number, self.kind = number, kind
        self.votes, self.boxes, self.scores = collections.Counter(), {}, {}
        self.last = k
        self.at = box
        self.add(k, votes, box)

    def add(self, k, votes, box):
        self.votes.update(votes)
        self.boxes[k], self.scores[k] = np.array(box, float), max(votes.values())
        self.at, self.last = np.array(box, float), k

    def name(self) -> str:
        """The vote, a class that names a colour before one that does not."""
        full = {n: v for n, v in self.votes.items() if '_' in n or n in ('gate', 'ball')}
        return max(full or self.votes, key=(full or self.votes).get)

    def split_vote(self) -> float:
        full = sorted((v for n, v in self.votes.items() if '_' in n or n in ('gate', 'ball')), reverse=True)
        return full[1] / full[0] if len(full) > 1 else 0.0

    def belief(self, order) -> dict:
        ks = sorted(self.boxes)
        span = order[ks[-1]] - order[ks[0]] + 1
        best = float(np.mean(sorted(self.scores.values(), reverse=True)[:5]))
        seen = len(ks) / span
        return dict(hits=len(ks), seen=round(seen, 2), best=round(best, 2), split=round(self.split_vote(), 2),
                    believed=len(ks) >= SHORT and seen >= SEEN and best >= SURE and self.split_vote() < 0.6
                    and ('_' in self.name() or self.kind not in ('flare', 'drum')))


def follow(looks) -> tuple:
    """`looks`: [(index, motion since the last or None, [agreed detections])]. Tracks, and index order."""
    live, done, order = [], [], {}
    for place, (k, m, got) in enumerate(looks):
        order[k] = place
        for t in live:
            if m is not None:
                t.at = carried(t.at, m)
        pairs = sorted(((alike(t.at, g[2]), a, b) for a, t in enumerate(live) for b, g in enumerate(got) if t.kind == g[0]), reverse=True)
        took, gave = set(), set()
        for s, a, b in pairs:
            if s > 0.25 and a not in took and b not in gave:
                live[a].add(k, got[b][1], got[b][2])
                took.add(a)
                gave.add(b)
        for b, g in enumerate(got):
            if b not in gave:
                live.append(Track(len(live) + len(done) + 1, k, g[0], g[1], g[2]))
        still = [t for t in live if place - order[t.last] <= GAP]
        done += [t for t in live if place - order[t.last] > GAP]
        live = still
    return done + live, order


def filled(track, order, back) -> dict:
    """A box in every picture from its first sighting to its last."""
    ks, out = sorted(track.boxes), {}
    for a, b in zip(ks, ks[1:]):
        out[a] = track.boxes[a]
        for place in range(order[a] + 1, order[b]):
            w = (place - order[a]) / (order[b] - order[a])
            out[back[place]] = track.boxes[a] * (1 - w) + track.boxes[b] * w
    out[ks[-1]] = track.boxes[ks[-1]]
    return out


def label(source, models, out, classes, rate, apart, write_every) -> dict:
    out = pathlib.Path(out)
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'{out} is not empty')
    (out / 'images').mkdir(parents=True)
    (out / 'labels').mkdir()
    looks, was, size = [], None, None
    for k, frame, _ in frames_of(source, rate):
        if frame is None:
            continue
        size = frame.shape[1], frame.shape[0]
        small = cv2.cvtColor(cv2.resize(frame, (480, round(480 * size[1] / size[0]))), cv2.COLOR_BGR2GRAY)
        m = moved(was, small) if was is not None and was.shape == small.shape else None
        if m is not None:
            m = m.copy()
            m[:, 2] *= size[0] / 480.0
        looks.append((k, m, agreed([net(frame) for net in models], classes)))
        was = small
        if len(looks) % 500 == 0:
            print(f'{len(looks)} pictures looked at', flush=True)
    tracks, order = follow(looks)
    back = {v: k for k, v in order.items()}
    boxes, doubt = collections.defaultdict(list), set()
    listed = []
    for t in tracks:
        b = t.belief(order)
        put = filled(t, order, back)
        listed.append(dict(number=t.number, name=t.name(), votes={n: round(v, 1) for n, v in t.votes.items()}, **b,
                           boxes={k: [round(float(v), 1) for v in x] for k, x in put.items()}))
        for k, x in put.items():
            if b['believed']:
                boxes[k].append((t.name(), x))
            elif max(t.scores.values()) > 0.2:
                doubt.add(k)
    seen, kept, props = Seen(apart, len(looks) + 1), 0, collections.Counter()
    for place, (k, frame, path) in enumerate(frames_of(source, rate)):
        if frame is None or place % write_every or not seen.new(fingerprint(frame)):
            continue
        stem = path.stem if path else f'{pathlib.Path(source).stem}_{k:06d}'
        cv2.imwrite(str(out / 'images' / f'{stem}.jpg'), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        rows = write_rows(boxes[k], classes, size)
        if k not in doubt:
            (out / 'labels' / f'{stem}.txt').write_text(rows)
            kept += 1
            props.update(n for n, _ in boxes[k])
    listed.sort(key=lambda t: (t['believed'], t['best'] * t['seen']))
    (out / 'tracks.json').write_text(json.dumps(dict(source=str(source), size=size, classes=classes, tracks=listed)))
    (out / 'data.yaml').write_text('names:\n' + ''.join(f'  {i}: {c}\n' for i, c in enumerate(classes)))
    got = dict(looked=len(looks), labelled=kept, in_doubt=len(doubt), tracks=len(tracks),
               believed=sum(t['believed'] for t in listed), props=dict(props))
    print(json.dumps(got))
    return got


def write_rows(boxes, classes, size) -> str:
    w, h = size
    rows = []
    for name, (x0, y0, x1, y1) in boxes:
        x0, x1 = np.clip([x0, x1], 0, w) / w
        y0, y1 = np.clip([y0, y1], 0, h) / h
        if name in classes and x1 - x0 > 0.001 and y1 - y0 > 0.001:
            rows.append(f'{classes.index(name)} {(x0 + x1) / 2:.6f} {(y0 + y1) / 2:.6f} {x1 - x0:.6f} {y1 - y0:.6f}\n')
    return ''.join(rows)


def self_test() -> int:
    """A gate swum past, missed in a third of its pictures and once called a drum, and a glint."""
    rng = np.random.default_rng(1)
    looks, truth = [], {}
    for k in range(60):
        m = np.array([[1, 0, 4.0], [0, 1, 0]])
        x = 100 + 4 * k
        truth[k] = np.array([x, 100, x + 200, 300.0])
        got = [['gate', {'gate': 0.7}, truth[k] + rng.normal(0, 2, 4), 1]] if rng.random() > 0.33 or k in (0, 59) else []
        if k == 30:
            got.append(['drum', {'drum_red': 0.9}, np.array([500, 50, 520, 70.0]), 1])
        if k % 9 == 0:                               # its colour is told wrong once in a while
            got.append(['flare', {'flare_red': 0.6} if k else {'flare_blue': 0.5}, np.array([20 + 4 * k, 80, 24 + 4 * k, 280.0]), 1])
        elif k % 3:
            got.append(['flare', {'flare_red': 0.6}, np.array([20 + 4 * k, 80, 24 + 4 * k, 280.0]), 1])
        looks.append((k, m if k else None, got))
    tracks, order = follow(looks)
    good = {t.name(): t for t in tracks if t.belief(order)['believed']}
    gate = filled(good['gate'], order, {v: k for k, v in order.items()}) if 'gate' in good else {}
    ok = (sorted(good) == ['flare_red', 'gate'] and len(gate) == 60
          and all(np.abs(gate[k] - truth[k]).max() < 10 for k in truth) and len(tracks) == 3)
    print('self-test', 'ok' if ok else f'FAIL {[(t.name(), t.belief(order)) for t in tracks]}')
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('source', nargs='?', help='a film, or a folder of pictures in name order')
    ap.add_argument('--model', action='append', default=[], help='a .pt of ours or any .onnx; more than one vote together')
    ap.add_argument('--out')
    ap.add_argument('--rate', type=float, default=8.0, help='pictures a second to look at')
    ap.add_argument('--every', type=int, default=4, help='write every so many of those')
    ap.add_argument('--apart', type=int, default=20)
    ap.add_argument('--size', type=int, default=640)
    ap.add_argument('--classes', nargs='*')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not (a.source and a.model and a.out):
        ap.error('a film, --model and --out are needed')
    import yaml

    from common import HERE
    from judge import Onnx, Torch
    classes = a.classes or yaml.safe_load((HERE / 'mix.yaml').read_text())['classes']
    models = [Onnx(m) if m.endswith('.onnx') else Torch(m, a.size) for m in a.model]
    label(a.source, models, pathlib.Path(a.out).expanduser(), classes, a.rate, a.apart, a.every)
    return 0


if __name__ == '__main__':
    sys.exit(main())
