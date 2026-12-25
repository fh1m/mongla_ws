#!/usr/bin/env python3
"""Find the props a public set shows and never marked, before a detector learns they are water.

    training/fill.py ~/arati_data/training/packs/v3 runs/v8n_v1/weights/best.pt ours.pt another.onnx
    training/fill.py --again ~/arati_data/training/packs/v4 runs/v8s_v3/weights/best.pt
    training/fill.py --self-test

A set that boxes only the blue drum teaches that the red one beside it is background. For the classes a
set leaves unmarked (it never names them, or `mix.yaml` says `missing`) several models look, and vote,
because one alone sees flares in empty water:

  two see it (0.25 or more), one of them surely (0.50)      its box is added, the surest one's
  two see it and neither surely, or one alone and surely    nobody knows: the picture goes to `aside/`
  one is added and one model saw another of its kind        a row of drums is marked whole or not at all: `aside/`
  a flare that is the leg of a marked gate                  models take one for the other: left out, and the
                                                            picture stays, since it teaches the difference
  a gate with a marked flare for a side                     it may be there or be the flare: `aside/`
  anything less                                             the picture stays as it is

With a single model, 0.60 is sure and 0.25 is not. The box of a prop already marked is never touched, and
the metal ball is not looked for: no model knows it well. `fill.json` says what was done to each set. A
pack is filled once. Use models that learnt from different pictures: two that learnt the same agree on
the same mistakes.

--again takes the best detector trained on the pack so far and looks for what a set does mark but missed in
one picture: 11 of 100 pictures said to be empty showed a gate, a drum or a flare. It learnt that they are
background and saw them all the same, so where it is sure (0.50) of a prop nobody marked, the picture goes to
`aside/`. Of 30 looked at about 24 held one; the rest are honest hard pictures lost.
"""
import argparse
import collections
import concurrent.futures
import json
import multiprocessing
import pathlib
import sys
import tempfile

import cv2
import numpy as np
import yaml
from PIL import Image

from common import boxes, coarse, label_of, orange, pictures
from train import at_full_speed
from judge import Onnx, Torch, overlap

MAYBE, SURE, ALONE = 0.25, 0.50, 0.60


def ours(name: str, classes) -> str:
    """Another model's class name in this pack's words."""
    if name in classes:
        return name
    return 'flare_orange' if orange(name) else (coarse(name) or '')


def same(a, b, name) -> bool:
    """`flare` for the orange flare and for the others: a second look at one prop must not make it two."""
    return overlap(a, b, coarse(name) == 'flare') > 0.3


def side_of(flare, gate) -> bool:
    """Whether the flare's box is where a side of the gate is, and as tall: then one is taken for the other."""
    middle, w = (flare[0] + flare[2]) / 2, gate[2] - gate[0]
    both = min(flare[3], gate[3]) - max(flare[1], gate[1])
    tall = max(flare[3], gate[3]) - min(flare[1], gate[1])
    return both > 0.6 * tall and min(abs(middle - gate[0]), abs(middle - gate[2])) < max(0.12 * w, flare[2] - flare[0])


def fill_one(looks, had, absent):
    """`looks` is one list a model of (class, score, box), `had` [(class, box)], in pixels. (boxes to add, is it in doubt)."""
    add, doubt, weak = [], False, set()
    flat = sorted(((s, m, n, b) for m, one in enumerate(looks) for n, s, b in one if s >= MAYBE), key=lambda x: -x[0])
    while flat:
        score, model, name, at = flat[0]
        alike = [x for x in flat if x is flat[0] or coarse(x[2]) == coarse(name) and same(at, x[3], name)]
        flat = [x for x in flat if not any(x is y for y in alike)]
        if name not in absent or any(coarse(n) == coarse(name) and same(at, b, name) for n, b in [*had, *add]):
            continue
        # A set that names one kind of flare: which kind the unmarked one is has to be agreed on as well.
        agree = len({m for _, m, n, _ in alike if n == name})
        sure = score >= ALONE if len(looks) == 1 else agree >= 2 and score >= SURE
        kind = coarse(name)
        if kind == 'flare' and any(n == 'gate' and side_of(at, b) for n, b in had):
            continue
        if kind == 'gate' and any(coarse(n) == 'flare' and side_of(b, at) for n, b in had):
            doubt = doubt or score >= SURE
        elif sure:
            add.append((name, at))
        elif len(looks) == 1 or score >= SURE or len({m for _, m, _, _ in alike}) >= 2:
            doubt = True
        else:
            weak.add(name)
    return add, doubt or any(n in weak for n, _ in add)


def _load(path):
    global _model
    cv2.setNumThreads(1)
    _model = Onnx(path, threads=1)


def _look(path):
    return _model(cv2.imread(str(path)))


def looks_of(model, paths, workers):
    """What `model` sees in every picture: a .pt in batches on the graphics card, an .onnx on every core."""
    if callable(model):
        return [model(cv2.imread(str(p))) for p in paths]
    if model.endswith('.onnx'):
        with multiprocessing.get_context('spawn').Pool(workers, _load, (model,)) as pool:
            return list(pool.imap(_look, paths, chunksize=16))
    net, out = Torch(model, 640), []
    with at_full_speed(), concurrent.futures.ThreadPoolExecutor(workers) as pool:
        batches = [paths[k:k + 32] for k in range(0, len(paths), 32)]
        ready = [pool.submit(_read, b) for b in batches[:4]]
        for k in range(len(batches)):                    # four batches ahead: the card does not wait for a disk
            out += net.many(ready.pop(0).result())
            if k + 4 < len(batches):
                ready.append(pool.submit(_read, batches[k + 4]))
    return out


def _read(paths):
    return [cv2.imread(str(p)) for p in paths]


def fill(folder: pathlib.Path, models, workers=8, only=()) -> dict:
    """`only` names the sources to look at, all without it. What the models saw is kept in `seen.json`."""
    if (folder / 'fill.json').exists():
        raise SystemExit(f'{folder} was filled before')
    classes = list(yaml.safe_load((folder / 'data.yaml').read_text())['names'].values())
    absent = {k: set(v.get('absent', ())) - {'ball'} for k, v in json.loads((folder / 'pack.json').read_text())['sources'].items()}
    todo = [(p, p.stem.rsplit('_', 1)[0]) for p in pictures(folder / 'images')]
    todo = [(p, s) for p, s in todo if absent.get(s) and (not only or s in only)]
    seen = []
    for m in models:
        seen.append(looks_of(m, [p for p, _ in todo], workers))
        print(getattr(m, '__name__', m), 'looked at', len(todo), flush=True)
    (folder / 'seen.json').write_text(json.dumps({p.stem: [[(n, round(float(s), 3), [round(float(v), 1) for v in b]) for n, s, b in one] for one in looks]
                                                  for (p, _), *looks in zip(todo, *seen)}))
    report = collections.defaultdict(collections.Counter)
    (folder / 'aside').mkdir(exist_ok=True)
    for (path, source), *looks in zip(todo, *seen):
        label = label_of(path)
        h, w = cv2.imread(str(path)).shape[:2]
        size = np.array([w, h] * 2)
        had = [(classes[c], np.array(b) * size) for c, *b in boxes(label)]
        add, doubt = fill_one([[(ours(n, classes), s, np.asarray(b)) for n, s, b in one] for one in looks], had, absent[source])
        report[source]['looked'] += 1
        if doubt:
            report[source]['aside'] += 1
            path.rename(folder / 'aside' / path.name)
            label.rename(folder / 'aside' / label.name)
        elif add:
            report[source]['filled'] += 1
            with open(label, 'a') as f:
                for name, at in add:
                    report[source][name] += 1
                    x0, y0, x1, y1 = np.clip(at / size, 0, 1)
                    f.write(f'{classes.index(name)} {(x0 + x1) / 2:.6f} {(y0 + y1) / 2:.6f} {x1 - x0:.6f} {y1 - y0:.6f}\n')
    out = {k: dict(v) for k, v in report.items()}
    (folder / 'fill.json').write_text(json.dumps(out, indent=1))
    return out


def unmarked(look, had) -> list:
    """What a model is sure of (`look`, as in `fill_one`) and no box in `had` accounts for, by kind."""
    return [coarse(n) for n, s, b in look if s >= SURE and coarse(n) and coarse(n) != 'ball'
            and not any(same(b, h, n) for k, h in had if coarse(k) == coarse(n))
            and not (coarse(n) == 'flare' and any(k == 'gate' and side_of(b, h) for k, h in had))
            and not (coarse(n) == 'gate' and any(coarse(k) == 'flare' and side_of(h, b) for k, h in had))]


def again(folder: pathlib.Path, model, workers=8) -> dict:
    """Goes on where it was stopped: `again.json` holds the last picture looked at."""
    classes = list(yaml.safe_load((folder / 'data.yaml').read_text())['names'].values())
    log = folder / 'again.json'
    after = json.loads(log.read_text())['after'] if log.exists() else ''
    paths = [p for p in sorted(pictures(folder / 'images' / 'train')) if p.name > after]
    (folder / 'aside').mkdir(exist_ok=True)
    for start in range(0, len(paths), 2048):
        some = paths[start:start + 2048]
        for path, look in zip(some, looks_of(model, some, workers)):
            label, (w, h) = label_of(path), Image.open(path).size
            had = [(classes[c], np.array(b) * [w, h, w, h]) for c, *b in boxes(label)]
            if unmarked([(ours(n, classes), s, np.asarray(b)) for n, s, b in look], had):
                path.rename(folder / 'aside' / path.name)
                label.rename(folder / 'aside' / label.name)
        log.write_text(json.dumps(dict(after=some[-1].name)))
        print(start + len(some), 'of', len(paths), flush=True)
    kept, aside = (collections.Counter(p.stem.rsplit('_', 1)[0] for p in pictures(d)) for d in (folder / 'images' / 'train', folder / 'aside'))
    out = {k: dict(looked=kept[k] + aside[k], aside=aside[k]) for k in sorted(kept | aside)}
    log.write_text(json.dumps(dict(after=paths[-1].name if paths else after, sources=out), indent=1))
    return out


def self_test() -> int:
    """Three pictures of a set that never marks drums: a sure drum, a doubtful one, and one marked already."""
    with tempfile.TemporaryDirectory() as td:
        td = pathlib.Path(td)
        for k in ('images', 'labels'):
            (td / k / 'train').mkdir(parents=True)
        for k, (shade, rows) in enumerate(((50, '0 .2 .2 .1 .1\n'), (100, ''), (150, '1 .5 .5 .2 .2\n'))):
            cv2.imwrite(str(td / f'images/train/a_{k:06d}.jpg'), np.full((100, 100, 3), shade, np.uint8))
            (td / f'labels/train/a_{k:06d}.txt').write_text(rows)
        (td / 'data.yaml').write_text('names: {0: gate, 1: drum}\n')
        (td / 'pack.json').write_text(json.dumps(dict(sources=dict(a=dict(absent=['drum'])))))

        def model(f):
            return [('drum_red', {50: 0.9, 100: 0.4, 150: 0.9}[int(f[0, 0, 0])], np.array([40, 40, 60, 60.0])), ('gate', 0.9, np.array([80, 80, 99, 99.0]))]
        got = fill(td, [model])['a']
        texts = [(td / f'labels/train/a_{k:06d}.txt') for k in range(3)]
        good = (got == dict(looked=3, filled=1, drum=1, aside=1) and texts[0].read_text().splitlines()[1] == '1 0.500000 0.500000 0.200000 0.200000'
                and not texts[1].exists() and texts[2].read_text().count('\n') == 1)
    a, b, far = (np.array(x, float) for x in ((10, 10, 30, 30), (11, 11, 31, 31), (60, 60, 80, 80)))
    vote = lambda *looks: fill_one([[('drum', s, x) for s, x in one] for one in looks], [], {'drum'})        # noqa: E731
    good &= ([len(vote(*v)[0]) for v in (([(.6, a)], [(.3, b)], []), ([(.9, a)], [], []), ([(.4, a)], [(.4, b)], []), ([(.6, a)], [(.6, far)], []))] == [1, 0, 0, 0]
             and [vote(*v)[1] for v in (([(.6, a)], [(.3, b)], []), ([(.9, a)], [], []), ([(.4, a)], [(.4, b)], []), ([(.4, a)], [], []))] == [False, True, True, False])
    gate, leg, beside = np.array([100, 100, 200, 200.0]), np.array([95, 98, 108, 202.0]), np.array([140, 98, 153, 202.0])
    two = lambda name, at, had: fill_one([[(name, 0.9, at)], [(name, 0.8, at)]], had, {name})              # noqa: E731
    good &= two('flare', leg, [('gate', gate)]) == ([], False) and len(two('flare', beside, [('gate', gate)])[0]) == 1
    good &= two('gate', gate, [('flare_orange', leg)]) == ([], True) and len(two('gate', gate, [('flare_orange', beside)])[0]) == 1
    row = fill_one([[('drum', .9, a), ('drum', .4, far)], [('drum', .8, a)]], [], {'drum'})
    good &= len(row[0]) == 1 and row[1]
    look = lambda name, at: unmarked([(name, 0.9, at)], [('gate', gate)])                                # noqa: E731
    good &= look('gate', gate) == [] and look('flare', leg) == [] and look('flare', beside) == ['flare'] and look('drum', a) == ['drum']
    print('self-test', 'ok' if good else f'FAIL {got}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pack', nargs='?', type=pathlib.Path)
    ap.add_argument('models', nargs='*')
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--only', nargs='*', default=[], metavar='SOURCE')
    ap.add_argument('--again', action='store_true', help='put aside what shows a prop its set missed')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.pack or not a.models:
        ap.error('name a pack and at least one model')
    done = again(a.pack.expanduser(), a.models[0], a.workers) if a.again else fill(a.pack.expanduser(), a.models, a.workers, a.only)
    for name, v in done.items():
        print(name, v)
    return 0


if __name__ == '__main__':
    sys.exit(main())
