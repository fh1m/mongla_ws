#!/usr/bin/env python3
"""Score any detector on the frozen exam (exam.py), ours or another team's, .pt or .onnx, and say how sure that is.

    training/judge.py runs/NAME/weights/last.pt other_team.onnx
    training/judge.py NEW.pt --against OLD.pt     # better, worse, or cannot tell
    training/judge.py --table                     # every score on the exam that counts now, best first
    training/judge.py --self-test

AP50 for each prop in each pool, and their mean, with the interval that 95 of 100 draws of the scenes fall in. Two models are
compared on the same draws, so what is hard for both does not hide the difference. What a mission feels is said beside it:
the share of props found at the bar where the model makes up one box in ten pictures, far, middling and near.
A flare is thin, and teams box it with or without its foot, so its overlap is taken over the smaller box.
What each model said is kept (`answers/`), so a better way of scoring needs no model run again.

Only load a .pt you trained: it can run code when it is opened. Another team's model comes as .onnx.
"""
import argparse
import datetime
import hashlib
import json
import pathlib
import sys

import cv2
import numpy as np
import yaml

from common import KINDS, RUNS, coarse, colour, orange

OVERLAP, QUIET = 0.5, 0.1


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
        return [[(self.names[int(c)], s, b) for c, s, b in zip(r.cls.tolist(), r.conf.tolist(), r.xyxy.cpu().numpy())] for r in out]


def overlap(a, b, thin):
    wide = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    size = [(x[2] - x[0]) * (x[3] - x[1]) for x in (a, b)]
    if not thin:
        return wide / max(sum(size) - wide, 1e-9)
    tall = max(0.0, min(a[3], b[3]) - max(a[1], b[1])) / max(a[3] - a[1], b[3] - b[1], 1e-9)
    return min(tall, wide / max(min(size), 1e-9))


def compare(got, truth, size) -> dict:
    """One picture's answer against what is in it: for each kind the marks `(score, right, how tall)`, and how tall each prop is."""
    got = sorted(got, key=lambda g: -g[1])
    got = [(n if coarse(n) or not orange(n) else 'flare_orange', s, np.asarray(b, float)) for n, s, b in got]
    out, told, named = {}, [], []
    for kind in KINDS:
        left = [(n, np.array(b) * size) for n, b in truth if coarse(n) == kind]
        tall = [(b[3] - b[1]) / size[1] for _, b in left]
        marks = []
        for name, s, at in (g for g in got if coarse(g[0]) == kind):
            near = [overlap(at, b, kind == 'flare') for _, b in left]
            k = int(np.argmax(near)) if near else -1
            ok = k >= 0 and near[k] >= OVERLAP
            marks.append((round(float(s), 4), int(ok), round(float((at[3] - at[1]) / size[1]), 4)))
            if ok:
                is_, b = left.pop(k)
                marks[-1] = (*marks[-1][:2], round(float((b[3] - b[1]) / size[1]), 4))
                if kind == 'flare':
                    told.append((round(float(s), 4), int(orange(is_) == orange(name))))
                if colour(is_) and colour(name):
                    named.append((round(float(s), 4), int(colour(is_) == colour(name))))
        out[kind] = dict(marks=marks, props=[round(float(t), 4) for t in tall])
    return dict(kinds=out, told=told, named=named)


class Sheet:
    """All marks of one kind in one set, ready to be scored again and again with the scenes drawn anew."""

    def __init__(self, rows, kind):
        """`rows`: `(scene, compare(...))` of every picture."""
        marks = [(s, ok, k) for k, r in rows for s, ok, _ in r['kinds'][kind]['marks']]
        marks.sort(key=lambda m: -m[0])
        self.score = np.array([m[0] for m in marks])
        self.ok = np.array([m[1] for m in marks], float)
        self.scene = np.array([m[2] for m in marks], int)
        n = max(k for k, _ in rows) + 1
        self.props, self.pictures = np.zeros(n), np.zeros(n)
        for k, r in rows:
            self.props[k] += len(r['kinds'][kind]['props'])
            self.pictures[k] += 1

    def ap(self, times=None) -> float:
        """AP50 with each scene counted `times[scene]` times."""
        times = np.ones(len(self.props)) if times is None else times
        truths = float(self.props @ times)
        if not truths:
            return float('nan')
        if not len(self.ok):
            return 0.0
        w = times[self.scene]
        good, all_ = np.cumsum(self.ok * w), np.cumsum(w)
        precise = np.maximum.accumulate((good / np.maximum(all_, 1e-9))[::-1])[::-1]
        return float(np.interp(np.linspace(0, 1, 101), good / truths, precise, right=0.0).mean())

    def at(self, bar) -> tuple:
        """The share found, and the false boxes a picture, at a bar."""
        on = self.score >= bar
        return (float(self.ok[on].sum() / self.props.sum()) if self.props.sum() else None), float((1 - self.ok[on]).sum() / self.pictures.sum())


def sheets(kept) -> dict:
    return {(where, kind): Sheet([(k, r) for k, r in rows], kind) for where, rows in kept['sets'].items() for kind in KINDS}


def mean_ap(sheets_, draws=None) -> float:
    ap = [s.ap(None if draws is None else draws[where]) for (where, _), s in sheets_.items() if s.props.sum()]
    return float(np.nanmean(ap))


def quiet_bar(sheets_, most=QUIET) -> float:
    """The lowest bar with at most `most` false boxes a picture over the whole exam. Models are compared there: 0.25 of one
    network is not 0.25 of another."""
    false = np.sort(np.concatenate([s.score[s.ok == 0] for s in sheets_.values()] or [np.zeros(0)]))[::-1]
    room = int(most * sum(s.pictures.sum() for (_, kind), s in sheets_.items() if kind == KINDS[0]))
    return float(np.nextafter(false[room], 2)) if len(false) > room else 0.02


def drawn(sheets_, rng) -> dict:
    """How often each scene of each set is drawn, once over."""
    return {where: rng.multinomial(len(s.pictures), np.ones(len(s.pictures)) / len(s.pictures)).astype(float) for (where, kind), s in sheets_.items() if kind == KINDS[0]}


def interval(sheets_, times=400) -> tuple:
    rng = np.random.default_rng(0)
    return tuple(float(v) for v in np.percentile([mean_ap(sheets_, drawn(sheets_, rng)) for _ in range(times)], (2.5, 97.5)))


def key_of(model) -> str:
    """What its answers are kept under: the file's own fingerprint, and how it was run when `FILE#way` says so (chip.py)."""
    file, _, way = str(model).partition('#')
    return hashlib.sha256(pathlib.Path(file).read_bytes()).hexdigest()[:12] + way.replace(' ', '')


def answers(model, size=640, sealed=False, net=None) -> dict:
    """What a model says of every picture of the exam, compared with the truth; from its file when it was asked before."""
    from exam import load
    exam, pools = load(sealed)
    file = RUNS / 'answers' / f'{exam}{"_sealed" if sealed else ""}' / f'{key_of(model)}_{size}.json'
    if file.exists():
        return json.loads(file.read_text())
    net = net or (Onnx(model) if str(model).endswith('.onnx') else Torch(model, size))
    out = dict(model=str(model), exam=exam, size=net.size, sealed=sealed, sets={}, boxes={})
    for where, pool in pools.items():
        rows, said = [], []
        for path, truth, scene in pool:
            frame = cv2.imread(str(path))
            whole = np.array([frame.shape[1], frame.shape[0]] * 2)
            got = net(frame)
            rows.append((scene, compare(got, truth, whole)))
            said.append([[n, round(float(s), 3), *(round(float(v), 4) for v in np.asarray(b) / whole)] for n, s, b in got if s >= 0.1])
        out['sets'][where], out['boxes'][where] = rows, said
    file.parent.mkdir(parents=True, exist_ok=True)
    part = file.with_suffix('.part')
    part.write_text(json.dumps(out))
    part.replace(file)
    return json.loads(file.read_text())


FAR = ((0.0, 0.1, 'far'), (0.1, 0.3, 'middle'), (0.3, 9.0, 'near'))        # by how tall the prop stands in the picture


def summary(kept) -> dict:
    """All that is said of a model: AP with its interval, and what it finds, far, middling and near, where it is quiet."""
    s = sheets(kept)
    bar = quiet_bar(s)
    rows = [r for pool in kept['sets'].values() for _, r in pool]
    size = {}
    for low, high, name in FAR:
        props = sum(low <= t < high for r in rows for k in KINDS for t in r['kinds'][k]['props'])
        got = sum(ok and sc >= bar and low <= t < high for r in rows for k in KINDS for sc, ok, t in r['kinds'][k]['marks'])
        size[name] = dict(props=props, found=got / props if props else None)
    pairs = {k: [ok for r in rows for sc, ok in r[k] if sc >= bar] for k in ('told', 'named')}
    sets = {}
    for (where, kind), sh in s.items():
        found, false = sh.at(bar)
        sets.setdefault(where, dict(pictures=int(sh.pictures.sum()), scenes=int((sh.pictures > 0).sum()), kinds={}))['kinds'][kind] = dict(
            truths=int(sh.props.sum()), ap=sh.ap() if sh.props.sum() else None, found=found, false=false)
    marks = [(sc, ok) for r in rows for k in KINDS for sc, ok, _ in r['kinds'][k]['marks']]
    sure = []
    for low in np.arange(0, 1, .1):
        some = [ok for sc, ok in marks if low <= sc < low + .1]
        sure.append([round(float(low + .05), 2), len(some), float(np.mean(some)) if some else None])
    return dict(model=kept['model'], exam=kept['exam'], sealed=kept['sealed'], size=kept['size'], ap=mean_ap(s), ap_95=interval(s), bar=bar,
                found={k: float(np.mean([sh.at(bar)[0] for (_, kind), sh in s.items() if kind == k and sh.props.sum()])) for k in KINDS},
                quiet=float(sum(sh.at(bar)[1] * sh.pictures.sum() for sh in s.values()) / max(1, len(rows))),
                by_size=size, orange_told=float(np.mean(pairs['told'])) if pairs['told'] else None,
                colour=float(np.mean(pairs['named'])) if pairs['named'] else None, sure=sure, sets=sets)


def difference(pairs, times=1000) -> dict:
    """The first of each pair against the second, on the same draws of scenes: `pairs` of kept answers, one pair a seed."""
    if len({k['exam'] for p in pairs for k in p}) != 1:
        raise SystemExit('scores of two exams do not compare')
    both = [(sheets(a), sheets(b)) for a, b in pairs]
    each = [mean_ap(a) - mean_ap(b) for a, b in both]
    rng, all_ = np.random.default_rng(0), []
    for _ in range(times):
        d = drawn(both[0][0], rng)
        a, b = both[rng.integers(len(both))]                    # the seed is drawn too: another training is another draw
        all_.append(mean_ap(a, d) - mean_ap(b, d))
    low, high = np.percentile(all_, (2.5, 97.5))
    agree = len({np.sign(e) for e in each}) == 1
    word = 'BETTER' if low > 0 and agree else 'WORSE' if high < 0 and agree else 'CANNOT TELL'
    return dict(word=word, by=float(np.mean(each)), low=float(low), high=float(high), each=[float(e) for e in each], seeds=len(pairs))


def against(pairs, size=640) -> str:
    """`size` is the input both are run at, or `(the first's, the second's)`: each at the one it was trained at."""
    one, two = size if isinstance(size, tuple) else (size, size)
    d = difference([(answers(a, one), answers(b, two)) for a, b in pairs])
    alone = '' if d['seeds'] > 1 else ' ONE SEED: how much luck a training has is not in this'
    return f'{d["word"]}, {d["by"]:+.3f} AP ({d["low"]:+.3f} to {d["high"]:+.3f}; by seed {", ".join(f"{e:+.3f}" for e in d["each"])}).{alone}'


def tell(r) -> None:
    print(f'{r["model"]}  {r["size"]} px, exam {r["exam"]}{" SEALED" if r["sealed"] else ""}')
    print(f'  AP {r["ap"]:.3f} ({r["ap_95"][0]:.3f} to {r["ap_95"][1]:.3f}). At {r["bar"]:.2f} it makes up {r["quiet"]:.2f} boxes a picture and finds '
          + ', '.join(f'{v:.0%} of {k}s' for k, v in r['found'].items()))
    print('  by size: ' + ', '.join(f'{k} {v["found"]:.0%} of {v["props"]}' for k, v in r['by_size'].items() if v['props'])
          + (f'; orange told {r["orange_told"]:.0%}' if r['orange_told'] is not None else '') + (f'; colour {r["colour"]:.0%}' if r['colour'] is not None else ''))
    for where, s in r['sets'].items():
        print(f'  {where:16s} {s["pictures"]:3d} of {s["scenes"]:3d} scenes  ' + ' | '.join(
            f'{k} AP {v["ap"]:.2f} found {v["found"]:.0%} false {v["false"]:.2f}' if v['truths'] else f'{k} false {v["false"]:.2f}' for k, v in s['kinds'].items()))


def self_test() -> int:
    truth = [('flare_red', (0.4, 0.2, 0.42, 0.8)), ('gate', (0.1, 0.1, 0.5, 0.6)), ('drum_blue', (0.6, 0.6, 0.8, 0.8))]
    size, rng = np.array([640, 480] * 2), np.random.default_rng(1)
    box = {n: np.array(b) * size for n, b in truth}

    def kept(find, make_up=0.0, seed=2, scenes_=60):
        r = np.random.default_rng(seed)
        rows = []
        for k in range(scenes_):
            for _ in range(2):
                got = [(n, .5 + .4 * r.random(), b) for n, b in box.items() if r.random() < find]
                got += [('gate', .3 + .4 * r.random(), box['gate'] + 300)] if r.random() < make_up else []
                rows.append((k, compare(got, truth, size)))
        return dict(model='x', exam='e', sealed=False, size=640, sets={'pool': rows}, boxes={})
    bad = []
    if mean_ap(sheets(kept(1.0))) != 1.0:
        bad.append('a perfect model is not')
    if mean_ap(sheets(kept(0.0))) != 0.0:
        bad.append('a blind one scores')
    dyed = compare([('flare_yellow', .9, box['flare_red'])], truth, size)
    if dyed['named'] != [(0.9, 0)]:
        bad.append('a wrong colour is not seen')
    if difference([(kept(.9), kept(.6, seed=3)), (kept(.9, seed=4), kept(.6, seed=5))], 200)['word'] != 'BETTER':
        bad.append('a far better model is not told')
    if difference([(kept(.8, seed=k), kept(.8, seed=k + 9)) for k in (11, 12)], 200)['word'] != 'CANNOT TELL':
        bad.append('two of a kind are told apart')
    one = kept(.8)
    copies = dict(one, sets={'pool': [(0, r) for _, r in one['sets']['pool']]})
    if not interval(sheets(copies), 50)[1] - interval(sheets(copies), 50)[0] < interval(sheets(one), 200)[1] - interval(sheets(one), 200)[0]:
        bad.append('one scene should give no spread at all, since it says nothing of another')
    noisy = summary(kept(.9, make_up=.8))
    if not (noisy['quiet'] <= QUIET + .01 and rng is not None):
        bad.append(f'the quiet bar is not quiet: {noisy["quiet"]}')
    print('self-test', 'ok' if not bad else f'FAIL: {bad}')
    return bool(bad)


def table(sealed=False) -> list:
    """The newest score of every model on the exam that counts now, best first."""
    from exam import LOCK
    now = yaml.safe_load(LOCK.read_text())['exam']
    file = RUNS / 'scores.jsonl'
    rows = [json.loads(r) for r in file.read_text().splitlines()] if file.exists() else []
    return sorted({r['model']: r for r in rows if r.get('exam') == now and r.get('sealed', False) == sealed}.values(), key=lambda r: -r['ap'])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='*')
    ap.add_argument('--size', type=int, default=640, help='the input a .pt is run at')
    ap.add_argument('--against', help='another model: which is better, and is that sure')
    ap.add_argument('--open-sealed', metavar='WHY', help='the sealed sets, for a model about to go on the vehicle; written down')
    ap.add_argument('--table', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if a.table:
        for r in table():
            print(f'{r["ap"]:.3f} ({r["ap_95"][0]:.3f} to {r["ap_95"][1]:.3f})  gate {r["found"]["gate"]:.0%} flare {r["found"]["flare"]:.0%} drum {r["found"]["drum"]:.0%} at {r["quiet"]:.2f} false  {r["model"]}')
        return 0
    if not a.models:
        ap.error('name a model')
    RUNS.mkdir(parents=True, exist_ok=True)
    now = datetime.datetime.now().isoformat(timespec='seconds')
    if a.open_sealed:
        with open(RUNS / 'sealed.jsonl', 'a') as f:
            f.write(json.dumps(dict(at=now, models=a.models, why=a.open_sealed)) + '\n')
    for m in a.models:
        if a.against:
            print(f'{m} against {a.against}: {against([(m, a.against)], a.size)}')
            continue
        row = dict(summary(answers(m, a.size, bool(a.open_sealed))), at=now)
        tell(row)
        with open(RUNS / 'scores.jsonl', 'a') as f:
            f.write(json.dumps(row) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
